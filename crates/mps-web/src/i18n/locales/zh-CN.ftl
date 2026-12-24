# MPS Motion Physics System — Simplified Chinese translations
# Fluent .ftl format (https://projectfluent.org/)

# ---- Navigation ----
nav-home = 首页
nav-quickstart = 快速入门
nav-architecture = 架构
nav-gravity = 引力模型
nav-integrators = 积分器
nav-formula = 公式模块
nav-voxel = 体素
nav-soft-body = 软体
nav-events = 事件
nav-arena = Arena
nav-batch = 批量碰撞体
nav-cosmos = 太空
nav-jni = JNI
nav-ffm = FFM
nav-api = API

# ---- Home page ----
home-hero-tag = MPS · 刚体物理引擎
home-hero-title = 运动物理系统 (米每秒)
home-hero-desc = 基于 { $rapier } 的双精度 Rust 物理引擎：{ $ffi } 个 C ABI 函数与 { $jni } 个 JNI 方法，把世界、刚体、碰撞、查询与事件完整交给 JVM。内置 { $gravity } 种引力模型、{ $integrators } 种轨道积分器、{ $modules } 个纯公式模块与 { $bodies } 个太阳系天体，由 { $tests } 项集成测试守护；另有一套可加载的 f64 GPU 栈（Vulkan、Ascend NPU）。
home-cta-quickstart = 快速入门
home-cta-api = API 参考

home-stat-tests = 集成测试
home-stat-formula-fns = 纯公式函数
home-stat-formula-modules = 公式模块
home-stat-celestial = 太阳系天体


home-mod-core-title = 核心引擎
home-mod-core-desc = World、刚体、碰撞体、关节、查询、控制器
home-mod-cosmos-title = 太空刚体演算
home-mod-cosmos-desc = CosmosWorld、可选轨道积分器（默认 Yoshida-4）、n-body 互引力、环境扰动
home-mod-physics-title = 物理系统
home-mod-physics-desc = 引力、地形、力注册表、事件系统、空气动力学、流体
home-mod-formula-title = 领域公式
home-mod-formula-desc = { $modules } 个纯公式模块 — 航天、天体物理、核物理、相对论、量子等。
home-mod-integration-title = 集成方案
home-mod-integration-desc = Arena 共享内存、JNI/FFM 绑定、可加载 f64 GPU 栈
home-mod-reference-title = 参考资料
home-mod-reference-desc = API 分组表、句柄与记录类型、ABI 稳定性契约



# ---- Formula mini-stat labels (home module grid) ----
formula-cat-spaceflight = 航天
formula-cat-nuclear = 核物理
formula-cat-mechanics = 力学
formula-cat-astrophysics = 天体物理
formula-cat-relativity = 相对论
formula-cat-quantum = 量子
formula-cat-electromagnetism = 电磁学
formula-cat-fluid = 流体力学

# ---- Quickstart page ----
quickstart-tag = / 快速入门
quickstart-title = 快速入门
quickstart-desc = 从零搭建 MPS 物理引擎开发环境。
quickstart-step1-title = 安装 Rust 工具链
quickstart-step1-desc = 安装当前 stable 版 Rust 工具链（edition 2024）和 cargo。推荐用 rustup。
quickstart-step2-title = 克隆仓库
quickstart-step2-desc = git clone 后进入 rigid-body 目录。
quickstart-step3-title = 构建核心库
quickstart-step3-desc = cargo build --workspace 编译全部 crate。
quickstart-step4-title = 运行测试
quickstart-step4-desc = cargo test --workspace 执行 { $tests } 项集成测试。
quickstart-step5-title = 生成 C 头文件
quickstart-step5-desc = cargo build -p mps-core -p mps-cosmos -p mps-unsafe 触发 cbindgen 生成 rigid_body.h、cosmos.h 与 mps_unsafe.h。

# ---- Architecture page ----
arch-tag = // MPS
arch-title = 架构概览
arch-desc = 自 Java 顶部到 Rapier 底部的 crate 分层与每帧数据流。
arch-stack-title = crate 堆栈
arch-stack-lead = 自顶向下：Java 绑定 → C ABI → mps-core → Rapier3D-f64。
arch-stack-diagram = Java 21 JNI / Java 25 FFM
  └─ Rust C ABI（{ $ffi } 个核心函数，另有 cosmos.h 与 mps_unsafe.h）
       ├─ mps-formula  — { $modules } 个纯公式模块
       ├─ mps-core     — 物理引擎 + Rapier 封装 (World、刚体、碰撞体、查询、事件)
       ├─ mps-cosmos   — 太空刚体 (独立世界、八级框架、轨道积分器)
       ├─ mps-arena    — 共享内存协议 (Arena v7、命令 v3、1 GiB 分段)
       ├─ mps-jni      — JNI 绑定 ({ $methods } 个方法, 含 cosmos batch)
       ├─ mps-ffm      — ABI 版本探针 + 公式层错误通道
       └─ mps-test     — 集成测试 (含 cosmos)
       GPU 后端在运行时加载：mps-gpu 通过 mps-gpu-abi v2 的 f64 契约调度 mps-cann / mps-vulkan。
arch-layers-title = 各层职责
arch-layer-formula-title = mps-formula
arch-layer-formula-desc = { $modules } 纯公式模块（航天 / 天体物理 / 核物理等）。无 WorldHandle 依赖，可独立调用。
arch-layer-core-title = mps-core
arch-layer-core-desc = Rapier3D-f64 封装 + 共享 Arena + C-ABI。World、刚体、碰撞体、关节、查询、力注册表、事件系统。
arch-layer-cosmos-title = mps-cosmos
arch-layer-cosmos-desc = CosmosWorld 独立物理域：八级框架层级，可选轨道积分器（默认 Yoshida-4）+ n-body 互引力。不与 mps-core 共享 World。
arch-layer-jni-title = mps-jni
arch-layer-jni-desc = Java 21 JNI 全绑定，位于 org.polaris2023.mps.MPSNative，共 { $methods } 个方法（含 cosmos 批量 API）。
arch-layer-test-title = mps-test
arch-layer-test-desc = { $tests } 项集成测试，并作为模块镜像 crate 校验源码结构。
arch-layer-ffm-title = mps-ffm
arch-layer-ffm-desc = JVM 首先加载的 ABI 版本探针（abi_version / abi_supports_ffm / abi_supports_jni），以及供直接调用 mps-formula 的宿主使用的公式层错误通道。
arch-flow-title = 每帧数据流
arch-flow-lead = 从 Java 帧渲染侧看 MPS 的 5 步循环：
arch-flow-step-1 = Java 端在头部 flags 中声明命令协议 v3 后，把刚体命令（位姿、速度、力）写入 Arena 的 64 字节命令槽，并读取已发布的刚体槽位——全程通过映射内存。
arch-flow-step-2 = 触发一次 world_step(world, dt) FFI 调用 — 跨边界的唯一同步点。
arch-flow-step-3 = mps-core 内部调度：ForceRegistry 聚合力 → Rapier 碰撞解算 → 方向约束求解 → 事件派发。
arch-flow-step-4 = Arena 布局 v7：引擎把每个刚体的 144 字节热槽（位姿、速度、四元数、flags）与每个碰撞体的 96 字节槽直接写入已映射的分段；头部 176 字节。
arch-flow-step-5 = Java 端零拷贝读取 Arena，渲染 / 物理抽取。事件通过 ring buffer 拉取。
arch-tenets-title = 设计准则
arch-tenet-zero-copy = 零拷贝：Java 与 Rust 通过共享内存 Arena 交换刚体状态，避免逐对象 JNI 读写。
arch-tenet-formula-pure = 公式层纯净：mps-formula 不依赖 WorldHandle 或 Rapier，可在任意上下文纯函数式调用。
arch-tenet-ffi-stable = C ABI 稳定：cbindgen 生成头文件；所有破坏性变更必须升 mps-ffm 的顶层 ABI 版本（abi_version）。
arch-build-title = 构建管线
arch-build-cbindgen = mps-core、mps-cosmos 与 mps-unsafe 在构建时各自经 mps-build-common 触发 cbindgen，生成 rigid_body.h、cosmos.h 与 mps_unsafe.h。
arch-build-xtask = xtask 自动统计 TEST_COUNT / JNI_METHOD_COUNT / CORE_FFI_COUNT，并刷新 mps-web/src/metrics.rs。

# ---- Gravity page ----
grav-tag = // mps-core
grav-title = 引力模型
grav-desc = mps-core 的引力是可插拔的 ForceLaw：牛顿引力与交叉验证引力共用 ForceLawType::NewtonianGravity 槽位，MOND 单独占一个槽位，world_register_terrain_gravity_* 一次只安装一个地形引力源。
grav-models-title = 模型目录
grav-models-lead = 力场模型覆盖从点质量到 GRAIL 月球质量瘤的完整精度区间。mps-core 通过 world_set_*_gravity 提供四种可选引力律；mps-cosmos 依据到中心天体的距离选用椭球、球谐或带谐模型。
grav-col-name = 名称
grav-col-use = 适用场景
grav-col-cost = 复杂度
grav-row-newton = 深空巡航；两体近似
grav-row-sh = 2R–10R 区间；地球的 EGM2008 展开附带至 8 阶。
grav-row-ellipsoid = 扁球体的闭合解势（Carlson 椭圆积分），适用于扁率较大的天体，无球谐截断。
grav-row-zonal = 绕自转轴 J2 到 J6 的带谐项；10R–100R 区间的中轨卫星动力学。
grav-row-quad = 任意四极张量积分
grav-row-poly = 小行星 / 不规则天体表面（Werner–Scheeres）
grav-row-mascon = 月球低轨使用内置的 12 个 GRAIL 质量瘤，按 Plummer 软化点质量建模。
grav-bodies-title = 内置天体
grav-body-earth-title = 地球 EGM2008
grav-body-earth-desc = EGM2008 系数附带至 8 阶（max_degree = 8）。
grav-body-moon-title = 月球 LP165 + Mascon
grav-body-moon-desc = LP165P 球谐（附带至 4 阶）加 12 个内置 GRAIL 质量瘤，用于月球低轨。
grav-body-mars-title = 火星 Mars50c
grav-body-mars-desc = Mars50c 系数附带至 3 阶，极区扁率 1/169.77。
grav-body-sun-title = 太阳点源
grav-body-sun-desc = JPL DE441 太阳 GM = 1.3271244004193938e20 m³/s²，是全部行星摄动的源头。
grav-auto-title = 自动模型选择
grav-auto-lead = mps-cosmos 每次求值都按探针到中心天体的距离（以赤道半径为单位）重新选择力场模型。
grav-auto-note = 低于 2R 时，天体有扁率则用椭球模型；2R–10R 在球谐系数可用且阶数不低于 2 时用球谐；10R–100R 用带谐 J2–J6；超过 100R 为点质量加 J2。1 m 以内点质量做 Plummer 软化。
grav-api-title = C ABI
grav-api-desc = 牛顿引力与交叉验证引力共用一个 ForceLawType::NewtonianGravity 槽位，注册其一即替换另一个；MOND 使用独立的 ForceLawType::MonDGravity 槽位，而世界均匀重力始终生效：

# ---- Integrators page ----
int-tag = // mps-formula
int-title = 辛积分器
int-desc = mps-formula::integrators 提供 leapfrog、Yoshida-4 与 15 级 Forest–Ruth 8 辛步进器及其 Kahan 补偿变体和后牛顿修正；mps-cosmos 在六种 OrbitIntegration 模式中选择 —— RapierForce、Verlet、Yoshida4、Yoshida4Kahan、ForestRuth8、ForestRuth8Kahan —— 默认 Yoshida4。
int-why-title = 为何用辛积分器
int-why-lead = 经典 RK4 在长时间轨道弧段会缓慢流失能量，轨道逐渐内旋。
int-why-body = 辛步进器保留哈密顿量结构：能量误差保持有界并振荡而非持续增长，因此万年级传播仍闭合。每个步进器都提供 _kahan 变体，将 f64 精度从约 15 位提升至约 30 位有效数字。
int-catalog-title = 积分器目录
int-col-name = 积分器
int-col-order = 阶数
int-col-notes = 备注
int-row-leapfrog = Kick-Drift-Kick；2 阶时间反转对称；轨道最常用。
int-row-yoshida4 = 4 阶分步对称（3 子步）；能量误差 ~O(dt⁴)。
int-row-forest-ruth = 15 个 leapfrog 子步的回文对称组合（Yoshida 1990 系数），8 阶；深空高精度场景。
int-kahan-title = Kahan 误差补偿
int-kahan-lead = 全部辛积分器有 _kahan 变体，通过 Kahan 算法补偿 f64 截断。
int-kahan-li-1 = 标准版能量稳定在 15 位有效数字。
int-kahan-li-2 = Kahan 版提升到 30 位有效数字。
int-kahan-li-3 = 仅在长弧闭合精度超出普通 f64 时使用；补偿更新每步需要额外加法。
int-kahan-note = Kahan 用补偿项 c = (t - sum) - y 维护求和，其中 y = value - c、t = sum + y。
int-pn-title = 后牛顿相对论修正
int-pn-lead = 在 GM 中心天体附近，相对论效应可观测。
int-pn-li-1pn = post_newtonian_1pn — 一阶后牛顿（Mercury 近日点）。
int-pn-li-2pn = post_newtonian_2pn —— O(1/c⁴) 径向修正；地球轨道多年仿真精度优于约 1 m。
int-pn-li-full = post_newtonian_full —— 完整试验粒子 1PN 加速度，含 4(r̂·v)v 项；2PN 项是独立入口。
int-adaptive-title = 自适应步长
int-adaptive-desc = adaptive_step_size + step_accepted 控制积分器步长：
int-diag-title = 数值诊断
int-diag-energy = 比能量 ε = v²/2 - GM/r — 应保持守恒。
int-diag-am = 比角动量 h = r × v — 辛积分器严格保持。
int-diag-kepler = keplerian_elements() 转六根数，监控半长轴漂移。

# ---- Formula page ----
form-tag = // mps-formula
form-title = 公式模块
form-desc = 独立纯 Rust crate：{ $functions } 个 pub fn，分布在 { $modules } 个公式模块中，覆盖航天到量子物理，零 Rapier / WorldHandle 依赖。
form-intro-pure = 全部公式位于独立 crate mps-formula — 纯 Rust 实现，不依赖 Rapier 或 WorldHandle。
form-mod-kepler = kepler.rs — 轨道周期 / 转移速度增量 / 六根数转换
form-mod-dynamics = dynamics.rs — 相对运动 / Clohessy-Wiltshire / 对接制导
form-mod-perturbation = perturbation.rs — J2/J3/J4 / 大气阻力 / 太阳光压
form-mod-propulsion = propulsion.rs — 推进器性能 / 太阳能供电 / 生命保障化学
form-mod-rotation = rotation.rs — 刚体姿态动力学 / 四元数
form-mod-thermal = thermal.rs — 热平衡 / 热管 / 辐射器 / 再入加热
form-mod-debris = debris.rs — 碰撞概率 / Whipple 防护 / 原子氧
form-mod-gnss = gnss.rs — GNSS 伪距 / 多频解算
form-mod-trajectory = trajectory.rs — 弹道 / 阻力与升力 / 滑翔轨迹
form-mod-astrophysics = astrophysics.rs — 恒星结构 / 初始质量函数 / 黑体辐射
form-mod-stellar = stellar.rs — 多方模型 / 造父周光关系 / 超新星光变
form-mod-galactic = galactic_dynamics.rs — 旋转曲线 / 星际介质
form-mod-cosmology = cosmology.rs — FLRW 度规 / 哈勃流
form-mod-helio = heliophysics.rs — 太阳风 / 日冕参数
form-mod-high-energy = high_energy_astro.rs — 脉冲星 / Eddington 光度 / 伽马暴余辉
form-mod-celestial = celestial_data.rs — JPL DE441 10 天体精密参数
form-mod-planetary = planetary_science.rs — 行星内部结构 / 潮汐
form-mod-mechanics = material_mechanics.rs — 应力应变 / 屈服准则
form-mod-material = material_mechanics.rs（子集）— 弹性 / 塑性 / 断裂 / 疲劳
form-mod-biomech = biomechanics.rs — 关节力矩 / 肌肉模型
form-mod-control = control_theory.rs — PID / LQR / 状态空间
form-mod-chaos = chaos.rs — Lorenz 吸引子 / Lyapunov 指数 / Logistic 映射
form-mod-topology = topology.rs — SIMP 拓扑优化 / 柔度灵敏度 / 密度过滤
form-mod-softbody = softbody.rs — 软体 / 弹簧-质点
form-mod-relativity = relativity.rs — 洛伦兹变换 / 时间膨胀
form-mod-transmission = transmission.rs — 齿轮 / 丝杠 / 摆线凸轮机械传动
form-mod-quantum = quantum.rs — 薛定谔方程 / 哈密顿量 / 自旋
form-mod-em = electromagnetism.rs — 麦克斯韦方程 / 坡印廷矢量
form-mod-nuclear = nuclear.rs — 衰变 / 半衰期 / 反应截面
form-mod-fluid = fluid.rs — Navier–Stokes / Euler / Bernoulli
form-mod-plasma = plasma.rs — 等离子体频率 / 磁流体
form-mod-superfluidity = superfluidity.rs — 超流氦 / 量子涡旋 / Gross-Pitaevskii
form-mod-continuum = continuum.rs — 连续介质力学
form-mod-physchem-title = 物理 + 化学
form-mod-physchem = physchem.rs — 反应动力学 / Gray-Scott / 反应扩散
form-mod-thermo = thermodynamics.rs — 熵 / 焓 / 热机效率
form-mod-molecular = molecular.rs — Lennard-Jones / 库仑 / 成对相互作用
form-mod-wave-optics = wave_optics.rs — 干涉 / 衍射 / 偏振
form-mod-acoustics = acoustics.rs — 声学 / 多普勒
form-mod-aero = rotor/ — 旋翼空气动力学：动量理论 / 叶素 / 翼型极曲线
form-support-title = 辅助模块
form-support-intro = mps-formula 内部几个共享原语，被 { $modules } 个模块复用：
form-call-title = 从 Java 调用
form-call-desc = 在 { $functions } 个 pub fn 中，只有带 extern C 包装的公式入口经 mps-ffm cdylib 发布；族前缀包括 chaos_ / em_ / wo_ / rel_ / sf_ / pl_。

# ---- Voxel page ----
vox-tag = // mps-core
vox-title = 体素系统
vox-desc = 稠密体素栅格 → 碰撞体构建 → 多面体引力桥接，全部位于 mps-core。
vox-overview-title = 概览
vox-overview-lead = collider_builder_create_voxels + collider_builder_build + world_insert_collider 构成从字节占用栅格到已插入碰撞体的端到端管线。
vox-overview-body = 适用于月球着陆器表面表示、不规则地形高程图，以及需要快速近场碰撞的环绕飞行仿真。
vox-grid-title = VoxelGrid 数据模型
vox-grid-desc = VoxelGrid<'a> 借用扁平 u8 体素数组，以及 size_x/y/z、逐轴 voxel_size_x/y/z 与 origin：
vox-grid-li-1 = voxels：扁平 u8 数组，0 = 空，任意非 0 = 固体；C ABI 精确读取 size_x*size_y*size_z 个字节
vox-grid-li-2 = size_x/y/z、voxel_size_x/y/z 与 origin 决定栅格在世界坐标中的位置（每轴每格米数）
vox-grid-li-3 = 借用语义：网格不拥有字节；C ABI 接收调用方指针，JNI 入口拷贝长度必须等于 size_x*size_y*size_z 的 byte[]
vox-build-title = collider_builder_create_voxels
vox-build-lead = collider_builder_create_voxels 返回 ColliderBuilderHandle；collider_builder_build 将其转为 ColliderMemHandle，交给 world_insert_collider。
vox-build-note = 四种模式：Cuboids、GreedyCuboids、SurfaceMesh 与 Auto。Auto 在实心格数不超过 small_voxel_limit 时用 Cuboids；动态体与低于 mesh_voxel_limit 的静态栅格用 GreedyCuboids；达到或超过 mesh_voxel_limit 的静态栅格用 SurfaceMesh；复合部件上限 1,000,000。
vox-terrain-title = 地形引力桥接
vox-terrain-desc = 不规则与行星地形引力位于 rapier::terrain_gravity，通过独立的 C ABI 求值函数暴露：
vox-terrain-li-direct = terrain_gravity_dem —— 对每个 DEM 单元直接求和，注册的 DEM 律即用此路径。
vox-terrain-li-fft = terrain_gravity_dem_fft —— 大于 100×100 的栅格用 DEM 总质量与质心的远场点质量近似；更小的栅格退回直接求和。
vox-terrain-li-poly = terrain_polyhedron_gravity —— Werner–Scheeres 常密度多面体引力。
vox-cases-title = 典型用例
vox-case-lunar-title = 月球表面着陆
vox-case-lunar-desc = 月球 100 m 网格 + 12 块 Mascon，仿真着陆器中途引力梯度扰动。
vox-case-terrain-title = 地形区域映射
vox-case-terrain-desc = DEM 高程 → VoxelGrid → 仿真器；与陆地飞行轨迹适配。
vox-case-proximity-title = 近场碰撞表现
vox-case-proximity-desc = 由于凸分解后碰撞体数量有限，n-body 结构体碰撞开销 O(N×log M)。

# ---- Events page ----
evt-tag = // mps-core
evt-title = 事件系统
evt-desc = 碰撞事件与接触力事件，三种派发模式，C 回调 ABI — 默认走旧版 Vec 队列，另可选无锁 SPSC ring buffer。
evt-types-title = 事件类型
evt-types-lead = world_step 发出两类物理事件记录，可从旧版 Vec 队列或可选的 event ring 读取。
evt-col-type = 类型
evt-col-fields = 字段
evt-row-collision = started, collider1, collider2, sensor, removed
evt-row-contact = collider1, collider2, total_force, total_force_magnitude, max_force_direction, max_force_magnitude
evt-modes-title = 派发模式
evt-mode-poll-title = 轮询
evt-mode-poll-desc = 事件追加到旧版 Vec 队列（默认模式），应用层在帧间读取，并用 world_clear_events 清空队列。
evt-mode-callback-title = 回调
evt-mode-callback-desc = 直接调度 unsafe extern "C" 回调，实时但要在回调内避免重 Rust 调用。
evt-mode-both-title = 两者
evt-mode-both-desc = 事件在同一步内写入 event ring 并派发给注册的回调。
evt-ring-title = 环形缓冲
evt-ring-desc = 高频路径使用 SPSC EventRing<T>，无锁单生产者 / 单消费者。
evt-ring-li-1 = MAX_EVENT_RECORDS = 16 384 是旧版 Vec 队列上限；ring 容量在初始化时指定（上限 1 000 000 条）。
evt-ring-li-2 = 生产者：world_step 期间 Rapier 事件处理器所在的物理线程。
evt-ring-li-3 = 消费者：Java 取出线程；world_drain_collision_event_ring 每次最多返回调用方缓冲区容量条记录。
evt-forces-title = ForceLaw 派发
evt-forces-lead = rapier::forces::ForceRegistry 类型化注册，每个 step 聚合 ForceReport。
evt-force-coulomb = CoulombFrictionLaw — 动 / 静摩擦 + 速度阈值。
evt-force-airdrag = AirDragLaw — Reynolds 自适应：Stokes / Newton 流区切换。
evt-force-external = ExternalForceLaw — 浮力 + 电磁 + 弹簧 + 万有引力组合。
evt-force-newton = NewtonGravityLaw — body-body N-body 两两吸引，可缩放 G。
evt-force-custom = 自定义 ForceLaw trait — 任意力结构在 register() 后自动调度。
evt-forces-note = ForceReport 含每体合力 / 力矩 / 力类型标签，可拼接到 UI 调试覆盖。
evt-abi-title = C 回调 ABI

# ---- Arena page ----
arena-tag = // mps-core
arena-title = 共享内存 Arena
arena-desc = DirectByteBuffer — Java 与 Rust 间刚体状态零拷贝桥；每帧仅一次 world_step FFI，无逐体 JNI。
arena-why-title = 为什么需要 Arena
arena-why-lead = 传统 JNI 每次读、每次写各要一次原生调用：100 个 body 时每帧 200+ 次调用、约 20 微秒的跨边界开销。
arena-why-body = 共享 arena 把刚体状态摊在一块 Java 可直接映射的原生内存里——单段 1 GiB，超出后最多 1024 段——读写都不跨 Rust 边界。每帧只有一次 worldStep JNI 调用。
arena-layout-title = 内存布局
arena-layout-desc = mps-arena 的线格式（MPS_ARENA_VERSION 7）：176 字节帧头（发布每个区域偏移）、144 字节 body 槽、96 字节碰撞体槽、64 字节 body 冷记录、128 字节关节记录、64 字节槽的命令环与事件环；按 1 GiB 分段映射，最多 1024 段。每个槽的 flags 第 0 位表示「与正在读的帧的上一帧不同」。
arena-mods-title = 子模块
arena-mod-header = mps-arena header.rs —— magic、version、flags（含命令协议握手）与每个区域的偏移。
arena-mod-layout = mps-arena layout.rs —— 64 字节命令线格式与每个 arena 的参数块。
arena-mod-ring = mps-arena ring.rs —— 无锁 SPSC 命令环与事件环。
arena-mod-holes = mps-arena holes.rs —— body、碰撞体、关节与 body 冷记录的写入器，以及 handle 映射与力报表。
arena-flow-title = 每帧协议
arena-flow-step-1 = Java 侧：每个改动往命令环写一个 64 字节命令槽（cmd_type 在 0、body_index 在 4、a0..a6 在 8..64），并递增 cmd_write。
arena-flow-step-2 = 一次 worldStep(world, dt) JNI 调用排空命令环、拒绝非法命令（计入 cmd_rejected）、推进物理并发布所有槽。
arena-flow-step-3 = Java 侧：用 frame_generation 前后夹读，直接从映射内存读 body 与碰撞体槽；命令以 arena body 索引指定目标，handle 映射是通往 crate handle 的唯一桥梁。
arena-flow-note = 全程没有 GetFieldID / CallObjectMethod，JNI 引用表保持为空。宿主在映射后一次性把命令协议 3 写进 header flags 的第 16..32 位；缺失或版本不同会让排空整批拒绝。
arena-java-title = Java 侧示例
arena-java-desc = worldGetArenaDirectByteBuffer 把原生 arena 包成 java.nio.ByteBuffer；分段 arena 必须逐段映射：

# ---- Cosmos page ----
cosmos-tag = // mps-cosmos
cosmos-title = 太空刚体演算
cosmos-desc = CosmosWorld — 独立的轨道尺度物理域，不与 mps-core 的 Rapier World 共享。
cosmos-what-title = 什么是 Cosmos
cosmos-what-lead = mps-cosmos 提供一个不共享 World 的轨道物理域。
cosmos-what-body = 与 mps-core 的 Rapier 步进不同,CosmosWorld 用显式选择的轨道积分器(RapierForce、Verlet、Yoshida4、ForestRuth8 或 Kahan 补偿变体)推进天体,并结合自适应天体引力、两两 n-body 互引力(n_body_acceleration_reduce)与面向大数量的 SIMD 远场单极路径(far_field_monopole_simd)。它专为长期轨道演化而生,无需刚体接触求解。
cosmos-mods-title = 子模块
cosmos-mod-kepler-title = kepler.rs
cosmos-mod-kepler-desc = 开普勒方程迭代 / 六根数 ↔ 笛卡尔转换。
cosmos-mod-dynamics-title = dynamics.rs
cosmos-mod-dynamics-desc = 双中心近似 / 第三体摄动 / 大气阻力。
cosmos-mod-perturbation-title = perturbation.rs
cosmos-mod-perturbation-desc = 潮汐力 / Yarkovsky / Poynting–Robertson。
cosmos-mod-propulsion-title = propulsion.rs
cosmos-mod-propulsion-desc = 齐奥尔科夫斯基方程 / 比冲 / 推进剂预算。
cosmos-mod-rotation-title = rotation.rs
cosmos-mod-rotation-desc = 四元数姿态动力学 / 自旋稳定。
cosmos-mod-thermal-title = thermal.rs
cosmos-mod-thermal-desc = 热平衡 / 太阳辐照 / 阴影进出循环。
cosmos-mod-debris-title = debris.rs
cosmos-mod-debris-desc = 碎片云演化 / Kessler 综合征模型。
cosmos-mod-gnss-title = gnss.rs
cosmos-mod-gnss-desc = L1/L5 伪距 / 多频消电离层解算。
cosmos-nbody-title = n-body 互引力
cosmos-nbody-lead = 每个 CosmosWorld 帧对全部已登记的 n-body 引力源两两计算 GM · m / r²,复杂度 O(N²)。
cosmos-nbody-note = N≤20 时直接两两法比 BH 树更快；这正是太阳系级仿真的规模。
cosmos-bodies-title = 天体目录 ({ $count })
cosmos-bodies-desc = JPL DE441 提供 10 个主天体(太阳到海王星)与 30 颗卫星的 GM、形状与谐波数据;它们经 cosmos_world_add_celestial / cosmos_world_add_moon 按需登记为引力源,因此新建的 CosmosWorld 不含任何天体。
cosmos-class-world-title = World 与天体
cosmos-class-world-desc = world.rs / bodies.rs —— CosmosWorld、中心天体 + 太阳、10 体 DE441 编目(经 cosmos_world_add_celestial / cosmos_world_add_moon 按需登记),以及 n-body 引力源登记(cosmos_world_add_n_body)。
cosmos-class-gravity-title = 引力
cosmos-class-gravity-desc = gravity.rs + integrator.rs —— 自适应天体引力(椭球、球谐、J2-J6 带谐、点质量)与两两 n-body 互引力(n_body_acceleration_reduce),含 SIMD 远场单极路径(far_field_monopole_simd),以及中心天体的 1PN/2PN 相对论项。
cosmos-class-integrator-title = 积分器
cosmos-class-integrator-desc = integrator.rs —— 六种可选模式:RapierForce、Verlet、Yoshida4(Rust 默认)、ForestRuth8,以及 Yoshida4Kahan / ForestRuth8Kahan,基于 verlet_step、explicit_highorder_step 与 advance_highorder_kahan 实现。
cosmos-class-orbit-title = 轨道与诊断
cosmos-class-orbit-desc = orbit.rs / orbit_diagnostics.rs — 六根数转换、Hill 半径（cosmos_hill_radius_for），以及用于监控漂移的状态快照。
cosmos-class-flight-title = 飞行与摄动
cosmos-class-flight-desc = flight/*（动力学、配平、稳定性）与 perturbation/* — 双中心动力学、第三体 / 光压 / 大气摄动，以及姿态配平。
cosmos-class-arena-title = 共享内存 Arena
cosmos-class-arena-desc = arena.rs + ffi.rs — SharedArena（COSMAREN），带 seqlock 保护的体槽；经 cosmos_world_get_shared_arena_address / _size 作为 DirectByteBuffer 暴露给 Java，与 core 的 arena 桥接平行。

# ---- Batch collider page ----
batch-tag = // Box3D
batch-title = 批量碰撞体管线
batch-desc = Box3D 风格批量插入 + 同材质合并 + 物理感预设，一次 ColliderSet::insert 摊销 N 个形状。
batch-pipeline-title = 管线流程
batch-pipeline-lead = 上层将 ColliderRequest 记录压入 ColliderBatch 管理器，合并兼容的静态形状为单个 compound，然后一次性插入。
batch-step-1-title = 构造请求
batch-step-1-desc = 填充 ColliderRequest 数组 — 形状、位姿、材质、碰撞组、父刚体。
batch-step-2-title = 选择预设
batch-step-2-desc = 传入 Box3DPreset 设定默认摩擦/弹性/密度/侵蚀/阻尼/CCD 步数/求解器迭代。
batch-step-3-title = 合并与插入
batch-step-3-desc = 同材质静态形状合并为单个 compound collider；不同材质或动态形状分组插入。
batch-step-4-title = 返回句柄
batch-step-4-desc = 返回每个生成的 collider 的 ColliderHandleRaw，上层可直接用于查询和后续操作。
batch-request-title = ColliderRequest 字段
batch-request-lead = 每条请求是一个 #[repr(C)] 扁平结构体，可构造连续数组传 (ptr, count) 给 FFI。
batch-col-field = 字段
batch-col-type = 类型
batch-col-desc = 说明
batch-col-scenario = 场景
batch-col-result = 结果
batch-field-shape = 形状描述符（shape_type + a/b/c/d 四个浮点）
batch-field-translation = 相对合并 collider 原点的局部平移
batch-field-rotation = 单位四元数局部旋转
batch-field-friction = 库仑摩擦系数（≥ 0）
batch-field-restitution = 恢复系数（≥ 0，通常 < 1）
batch-field-density = 质量密度（≥ 0，静态形状忽略）
batch-field-collision-groups = 碰撞组成员位掩码
batch-field-solver-groups = 求解器组成员位掩码
batch-field-body-parent = 非零时绑定到指定刚体
batch-field-is-sensor = 非零时为传感器（无碰撞响应）
batch-field-erosion-margin = 侵蚀裕度，仅对圆角形状有效；0 = 无侵蚀
batch-preset-title = Box3D 物理感预设
batch-preset-lead = 三种内置预设覆盖常见沙盒物理场景，也可通过 FFI 构造器获取。
batch-preset-default-title = 默认
batch-preset-default-desc = 平衡型 — 中等摩擦、轻微弹性、适度阻尼。适合通用沙盒。
batch-preset-sticky-title = 粘性
batch-preset-sticky-desc = 不反弹、高摩擦。适合地面/墙壁等静态几何体。
batch-preset-bouncy-title = 弹跳
batch-preset-bouncy-desc = 低摩擦、高弹性、更多 CCD 子步。适合弹跳/堆积演示。
batch-merge-title = 合并策略
batch-merge-lead = 管理器按材质、碰撞组与求解组、传感器标志、事件/钩子掩码、侵蚀裕度、父刚体分组，同组静态形状合并为 compound。
batch-merge-same-material = 同材质 + 同碰撞组 + 静态
batch-merge-compound = 合并为单个 compound collider（一次 insert）
batch-merge-diff-material = 不同材质或不同碰撞组
batch-merge-separate = 各自独立 collider（多次 insert）
batch-merge-dynamic-parent = 绑定到动态刚体
batch-merge-attach = 通过 insert_with_parent 附着到父刚体
batch-merge-sensor = 传感器标志为真
batch-merge-sensor-result = 传感器 collider 不参与碰撞响应，仅触发事件
batch-erosion-title = 侵蚀 (Erosion)
batch-erosion-lead = Rapier/parry 无内置 clone_eroded API，我们重建形状为圆角变体，border_radius = erosion_margin。
batch-erosion-cuboid = 将硬边长方体转为圆角长方体，堆积时减少抖动。
batch-erosion-cylinder = 圆柱体转圆角圆柱，边缘接触更平滑。
batch-erosion-cone = 圆锥转圆角圆锥，尖端钝化避免穿透。
batch-erosion-note = Ball / Capsule 等形状本身已圆滑，侵蚀不改变其几何。Ball 和不支持的形状回退到 shape_from_desc。
batch-ffi-title = FFI 入口
batch-ffi-lead = 全部 pub extern "C" fn，载荷为 #[repr(C)] 扁平结构体，cbindgen 生成 rigid_body.h 头文件。
batch-limits-title = 容量限制
batch-limit-max-requests = MAX_BATCH_REQUESTS = 100 000 — 单批次最大请求数。
batch-limit-max-compound = MAX_COMPOUND_PARTS = 50 000 — 单个 compound 最大部件数。
batch-limit-erosion-zero = erosion_margin = 0 时跳过圆角重建，直接使用原始形状。
batch-example-title = Rust 使用示例
batch-example-lead = 构造 ColliderRequest 数组，传入 batch_add_colliders，同材质自动合并为 compound。

# ---- JNI page ----
jni-tag = // mps-jni
jni-title = Java JNI 绑定
jni-desc = mps-jni 经 jni! / jni_e_c! / jni_space! 宏导出 { $methods } 个方法到 org.polaris2023.mps.MPSNative。
jni-codegen-title = 宏代码生成
jni-codegen-lead = 三套声明式宏把 Rust 闭包自动包成 JNI export_named 符号，类型表在 @ty / @default 内集中维护。
jni-codegen-body = jni! 用于不需要 JNIEnv 的普通方法；jni_e_c! 为需要 JNIEnv / jclass 的入口显式声明 env / class（cosmos 加载/保存、字符串、字节数组）；jni_space! 是形状与 jni! 完全相同的 cosmos 入口。扩展出来的类型表都与 jni! 的保持同步。
jni-codegen-note = 宏体把 closure 用 catch_unwind(AssertUnwindSafe) 包住，导出失败时回落到 @default 而不是让 JVM 进程崩。
jni-panic-title = panic 隔离
jni-panic-lead = 任何 Rust 端 panic 都被 catch_unwind 兜成 ERR_INTERNAL，并返回该返回类型的失败值（句柄和索引为 -1、布尔为 false、引用为 null）。
jni-panic-body = JVM 进程一旦 abort 几乎不可恢复，故每个 export fn 内嵌 panic 兜底；副作用是脏状态——调用方应把可疑调用夹在 world_step 之间并检查 last_error_code()。
jni-mangle-title = 符号重整（symbol mangling）
jni-mangle-desc = export_name 必须与 Java 类 FQN 严格对齐：'.' 转下划线，标识符内的 '_' 转成 '_1'。
jni-col-class = Java 类
jni-col-symbol = 导出符号前缀
jni-mangle-note = 漏写 _1 会导致 System.load 成功但 dlsym 失败 → UnsatisfiedLinkError；库名是 mps（mps-jni 的 [lib] 名），本身不含下划线、无需 _1 —— _1 转义只作用于类 FQN 标识符里的下划线。
jni-groups-title = API 分组（{ $ffi } 个 extern C 入口）
jni-group-abi-title = ABI / 版本
jni-group-abi-desc = abiVersion / abiSupportsFfm / abiSupportsJni / abiLastErrorCode / abiLastErrorMessage / abiClearLastError / tyndallSourceAbiVersion。错误槽是按 cdylib 隔离的线程局部变量，必须从报错的那个库读取。
jni-group-world-title = world_*
jni-group-world-desc = 创建 / 步进 / 销毁 / 重力 / 力律安装 / 事件注册。{ $count } 个 FFI 入口。
jni-group-rb-title = rigid_body_*
jni-group-rb-desc = builder 链 / 状态读写 / 锁定轴 / mass_properties。{ $count } 个 FFI 入口。
jni-group-collider-title = collider_*
jni-group-collider-desc = 形状构造 / 摩擦弹性 / 碰撞组 / 传感器。{ $count } 个 FFI 入口。
jni-group-query-title = query_*
jni-group-query-desc = ray_cast / shape_cast / point / intersection / R树剔除。{ $count } 个 FFI 入口。
jni-group-events-title = events / ForceLaw
jni-group-events-desc = 碰撞事件 + 接触力事件 ring buffer；Coulomb / AirDrag / Newton / 自定义力律安装。
jni-group-forces-title = 物理力律（C1–C4 扩展）
jni-group-forces-desc = 太阳风动压 / Eddington 光压 / X 射线辐照 / 脉冲星磁偶极力矩 / Jeans 逃逸 / MOND 引力。
jni-group-aero-title = 空气动力学 / 流体
jni-group-aero-desc = aero_apply_surfaces / aero_apply_voxel_grid / 流体 AABB 阻力与浮力。
jni-group-arena-title = Arena 零拷贝桥
jni-group-arena-desc = worldGetArenaDirectByteBuffer / cosmosWorldGetArenaDirectByteBuffer 把共享 Arena 封装成 java.nio.ByteBuffer；分段 Arena 没有单一缓冲，需通过各分段的 address / size 入口映射。
jni-group-cosmos-title = cosmos_*
jni-group-cosmos-desc = CosmosWorld 创建 / 天体注册 / n-body 互引力 / Verlet 推进 / step_n 批量。
jni-group-spaceflight-title = spaceflight_*
jni-group-spaceflight-desc = 轨道摄动 / 比冲 / 推进剂预算 / 出加速结果到 native 缓冲（out_accel）。
jni-group-disaster-title = disaster_*
jni-group-disaster-desc = disaster_add_typhoon / disaster_add_tornado / disaster_add_hail / disaster_apply_forces：台风、龙卷风、冰雹场驱动刚体。
jni-group-volcano-title = volcano_*
jni-group-volcano-desc = volcano_add / volcano_apply：火山烟柱流场、火山弹弹射与刚体加热/渐进熔化。
jni-handle-title = 句柄打包
jni-handle-lead = RigidBodyHandle 折成单个非零 jlong：mps-core 把 generation 放在高 32 位、index 放在低 32 位，再整体加一；cosmos 世界把 index 放高 32 位、generation 放低 32 位，同样加一。加一让第一个句柄不会与 Java 端的失败哨兵 0 相撞。
jni-handle-note = 不拆成两个 jint 是为了与 RigidBodyHandleRaw 的 ABI（单 u64）对齐，避免 JNI 端两次读之间的 generation race。
jni-arena-title = 零拷贝 Arena 桥
jni-arena-lead = worldGetArenaDirectByteBuffer 用 NewDirectByteBuffer（Java 1.4 起的标准 JNI API）把原生 Arena 内存直接暴露成 java.nio.ByteBuffer；分段 Arena 会被拒绝，必须逐段映射。
jni-arena-body = Java 侧纯用 DoubleBuffer 读写，不再走 JNI upcall；per-frame 的 native→jdoubleArray 复制消失，热路径里几乎看不见 JNI 调度。分段 Arena 没有单一缓冲，需通过 worldGetArenaSegmentAddress / Size 逐段映射。
jni-deploy-title = 部署
jni-deploy-lib = cargo build --release -p mps-jni 产物 mps.dll 放进 src/main/resources/natives/。
jni-deploy-load = Java 端按架构 System.loadLibrary("mps")；加载失败时 UnsatisfiedLinkError 会带出错的符号名。
jni-deploy-version = ABI 通过 abiVersion() 商谈；当前 mps-web 自报 v{ $version }，运行时不匹配应由调用方主动 abort。
# ---- Debug replay page ----
nav-debug-replay = 调试回放
replay-tag = // MPS
replay-title = 调试录制与回放
replay-desc = Jolt-Viewer 风格的捕获/回放：debugRecording* JNI 面录制 13-lane 体快照环形缓冲，并导出可被 Canvas 渲染器解码的回放 blob。
replay-lifecycle-title = 录制生命周期
replay-lifecycle-lead = 环形缓冲采用 Jolt-Viewer 溢出语义：写满后覆盖最旧帧，录制占用永不超过容量上限。
replay-lifecycle-note = 未录制时 capture 是静默 no-op，热路径可在每次 step 后无条件调用。max_frames 上限为 MAX_OUTPUT_CAPACITY；容量非法时 start() 返回 0 并置 ERR_INVALID_ARGUMENT。
replay-blob-title = 导出 blob 布局
replay-blob-desc = debugRecordingExport 两段式：先以 out = 0 查询总 f64 槽数，分配后再调一次。所有值都是 f64（handle 与 magic 以原始位型承载）。
replay-col-slot = 槽位
replay-col-value = 值
replay-col-meaning = 含义
replay-row-frame-count = 保留帧数。
replay-row-dropped = 环形溢出丢弃的最旧帧数（未溢出为 0）。
replay-row-magic = 帧头。magic 槽承载 ASCII 标签 MPSDR01..MPSDR05 的 f64 位型；版本决定后面跟哪些帧尾段：01 无、02 事件、03 作用域与绑定、04 再加扇区元数据、05 再加域段。
replay-row-body-count = 本帧捕获的已启用体数。
replay-row-dt = 帧步长（秒）——捕获时的 step dt。
replay-row-handle = 打包 RigidBodyHandleRaw u64，与 worldBodySnapshot 同一打包：高 32 = generation，低 32 = arena 索引，整体加一使 0 表示无效。
replay-row-lanes = 每体 13 个 f64：0 = x、1 = y、2 = z、3..7 = 四元数 (i,j,k,w)、7..10 = 线速度、10..13 = 角速度——与 worldBodySnapshot 相同的 13-lane 布局，权威 lane 表见 rigid_body.h 的 BodySnapshot 文档。
replay-blob-note = blob 按原生字节序写出；用 ByteOrder.nativeOrder() 的 DoubleBuffer 读取。录制期间也可用 debugRecordingFrame 逐帧读（布局不含开头 frame_count/dropped 两槽）。
replay-java-title = 最小 Java 回放循环
replay-java-lead = 零新依赖：用 java.lang.foreign（Arena + MemorySegment）承载 blob，加任意 Canvas/BufferedImage 渲染器做固定轴正交投影。
replay-java-note = 示例只保留渲染所需的位姿；需要运动矢量或轨迹线时保留速度 lane。每个帧尾段都按计数跳过，因此 v1 到 v5 的位姿循环完全一致。handle 跨帧稳定，实体颜色/标签在整个录制期间保持一致。
replay-recenter-title = 浮动原点交互
replay-recenter-lead = 长距航线 recenter 会把所有体平移同一偏移；录制帧坐标恰好跳变一次。
replay-recenter-note = 以 pivot 相对坐标渲染，跳变在画面上不可见。cosmosWorldRecenter 必须在两次 step 之间调用，绝不能在 step 中途；它写回实际施加的平移（-pivot），帧图非空的世界会拒绝并给出零偏移。
replay-viz-title = 轨迹查看器
replay-viz-lead = 下图是内置双帧样例在渲染期解码出的每体 XZ 俯视轨迹（每条 handle 一条折线，圆点 = 起点，圆环 = 终点）。
replay-viz-hint = Rust 解码器同时接受 MPSDR01（v1）与 MPSDR02（v2 含事件段）帧；内置样例末尾带 1 个 collision-start 事件，图中以角标显示。
replay-viz-note = 这张静态图来自内置样例。要检查真实导出，请把 blob 粘贴到下方的浏览器内解码器，无需服务器。
replay-events-title = 帧尾段（v2 到 v5）
replay-events-lead = start 之后调用 debugRecordingEnableEvents 开启：之后的帧带 MPSDR02 magic 与事件段。推入帧作用域或绑定会把帧升到 MPSDR03，推入恒星扇区元数据升到 MPSDR04，推入宇宙域条目升到 MPSDR05。
replay-events-note = 每个版本只追加段，且每段都以计数槽开头，旧查看器可以跳过自己不认识的段。事件 kind：1 = 碰撞开始、2 = 碰撞结束、3 = 接触力、4 = 跨帧换父（handleB 为新帧 id + 1）；每事件 5 个 f64 槽。
replay-auto-title = 自动 recenter
replay-auto-lead = 不用在 Java 侧自己判断时机：每帧 step 后调一次 cosmosWorldAutoRecenter，距原点超过阈值才以 pivot 刚体为参考重定位。
replay-auto-note = 返回 1 = 本次真的平移了（offset 已写入），0 = 未触发：threshold 小于等于 0、threshold 非有限、pivot 不存在或 pivot 位置非有限，都会返回 0 且不平移。帧图非空的世界同样拒绝，offset 为零。
replay-decoder-title = 在浏览器内解码 blob
replay-decoder-lead = 把导出 blob 的 Base64 粘贴到下面，本页用 atob + DataView 在本地解码。数据不会上传：站点是静态导出，没有后端。
replay-input-label = Base64 blob（空白与换行会被忽略）
replay-input-placeholder = 粘贴 Base64，然后点解码（Ctrl+Enter）。
replay-decode-action = 解码
replay-decode-idle = 等待粘贴 blob。
replay-decode-ok = 解码完成。
replay-decoder-note = 渲染前会校验 magic、frame_count、body_count、dt 以及每体 13 个 lane；非法 blob 只报第一个错误，不显示半截数据。解码器只接受 v1 与 v2 帧布局，遇到 MPSDR03 到 MPSDR05 会报不支持；上方 Java 示例则按计数跳过它们的帧尾段。
replay-field-frames = 帧数
replay-field-dropped = 丢弃
replay-field-events = 事件
replay-field-frame = 帧
replay-field-bodies = 体数
replay-field-dt = 步长
replay-field-handle = handle
replay-field-lanes = lanes
replay-err-empty = 请先粘贴 Base64 blob。
replay-err-base64 = 这不是合法的 Base64。
replay-err-length = 解码后的字节数不是 8 的倍数，不可能是 f64 槽数组。
replay-err-short = blob 太短：缺少 frame_count/dropped 头。
replay-err-frame-count = frame_count 不是非负整数。
replay-err-magic = 帧 magic 错误：应为 MPSDR01 或 MPSDR02。
replay-err-version = 不支持的 MPSDR 版本。
replay-err-header = 帧头被截断。
replay-err-body = body_count 非法或 body 表被截断。
replay-err-dt = 帧 dt 不是有限数。
replay-err-events = v2 事件段非法或被截断。
# ---- FFM page ----
ffm-tag = // MPS
ffm-title = Java FFM 绑定
ffm-desc = Foreign Function & Memory API（JEP 454）的 ABI 探测与版本协商入口，面向 Java 25+ 调用方。
ffm-what-title = FFM 在这里的角色
ffm-what-lead = mps-ffm 是个小型探测 cdylib：ABI 版本号、能力位、按 cdylib 隔离的错误槽说明，以及三个自检探针。
ffm-what-body = 真正的 rigid_body.h 入口仍由 Java 端用 Linker.downcallHandle 直接 down-call；crates/mps-ffm 不复制任何方法签名。它的职责是让 Java 在加载 .dll/.so 的第一时间拿到 abi_version()、判断走 FFM 还是 JNI，并通过 last_error_* 读取公式层的错误槽。
ffm-surface-title = ABI 表面
ffm-surface-lead = 一个 u32 版本入口、四个 #[repr(C)] Bool 能力位、一条按 cdylib 隔离的错误槽静态说明，以及三个 u32 自检探针。
ffm-surface-note = 这条边界不交出世界句柄：录制探针自己创建并销毁 world。Java 先调这些入口，再切到 world_create / world_step。
ffm-vs-title = JNI vs FFM 对比
ffm-col-feature = 特性
ffm-row-min-java = 最低 Java
ffm-row-binding = 绑定方式
ffm-row-jni-bind = Java 端 native 方法 + 显式 export_name 符号
ffm-row-ffm-bind = Linker.downcallHandle + FunctionDescriptor
ffm-row-overhead = 调用开销
ffm-row-jni-over = 高（每次调用经 JNIEnv）
ffm-row-ffm-over = 近原生（编译期 ABI 直链）
ffm-row-memory = 内存管理
ffm-row-jni-mem = GetXxxArrayElements + 释放
ffm-row-ffm-mem = MemorySegment 直接切片 Arena
ffm-row-panic = panic 兜底
ffm-row-jni-panic = catch_unwind 兜 ERR_INTERNAL
ffm-row-ffm-panic = 调用方必须自洽约 Rust 约定（未定义行为）
ffm-layout-title = Linker downcall 布局
ffm-layout-desc = Java 端按 C ABI 写 FunctionDescriptor 描述参数与返回类型，Linker 生成方法句柄，invokeExact 调用。
ffm-header-title = C ABI 输入
ffm-header-lead = Java 把 rigid_body.h 当作契约，自己用 memory layout 镜像 #[repr(C)] 结构体。
ffm-header-cbindgen = cbindgen 生成的 rigid_body.h 约 17000 行，是唯一的事实依据。
ffm-header-structs = Vec3 / Quat / ShapeDesc / 事件记录等全部 #[repr(C)] 平铺，Java MemoryLayout 计算偏移。
ffm-header-load = Linker + SymbolLookup.loaderLookup() 加载 mps-ffm 探针，没有 JNIEnv 依赖。
ffm-header-note = cbindgen 改了任何字段，Java 端的 layout 描述必须同步更新；abi_version() 是版本守门人。
ffm-alloc-title = 分配策略
ffm-alloc-segment-title = MemorySegment
ffm-alloc-segment-desc = 每次调用临时申请一个 segment，arena 分配器统一关闭，生命周期明确。
ffm-alloc-arena-title = 共享 Arena
ffm-alloc-arena-desc = 大量状态读写走 mps-core 的 Arena；Java 直接封装原生地址（ByteBuffer 或 MemorySegment），零拷贝，一次映射一个分段。
ffm-alloc-shared-title = 共同基础
ffm-alloc-shared-desc = JNI 与 FFM 两条路径共用 mps-core 的 Arena 状态，殊途同归。
ffm-status-title = 当前状态
ffm-status-body = mps-ffm 仍是能力探测 crate；JEP 454 的全量 downcall 绑定由 Java 端运行时构造，未占生成器路径。
# ---- API Reference page ----
api-tag = // MPS
api-title = API 参考
api-desc = crates/mps-core/include/rigid_body.h 公开 { $total } 个 pub extern C 入口。
api-header-title = 头文件表面
api-header-lead = cbindgen 0.29.4 由 mps-core build.rs 生成，{ $total } 个 FFI 函数，另附一张常用 #[repr(C)] 句柄与记录类型表。
api-header-body = 严禁手改——任何改动来自 mps-core rapier 模块的 pub extern C，build 时自动重生成。
api-prefix-title = 函数前缀分组
api-prefix-lead = 导出函数名按物理子系统定前缀，grep 一下前缀就能列出该模块的全部入口。
api-col-prefix = 前缀
api-col-count = 数量
api-col-domain = 职责
api-row-world = World / 引力 / 力律 / 事件 / 步进
api-row-rigid = RigidBody 状态 / mass / 锁定
api-row-collider = 形状 / 摩擦 / 碰撞组 / 传感器
api-row-query = Ray cast / shape cast / 点投 / 缝击
api-row-disaster = 台风 / 龙卷风 / 冰雹灾害源（世界侧）。
api-row-volcano = 火山喷发：烟柱 / 火山弹 / 熔化（世界侧）。
api-prefix-note = 上表六组只是 CORE_FFI_COUNT 的一部分；其余前缀（soft_body_ / space_ / fluid_ / character_ / tyndall_ / anvilkit_ / events / force law）见各自的专题小节。
api-handles-title = 常用句柄类型
api-col-type = 类型
api-col-scope = 作用域
api-handle-world = 物理世界，生命周期由 cargo 创建到 world_destroy。
api-handle-rigid = 刚体索引+代，u64 打包，跨调用复用。
api-handle-collider = 碰撞体索引+代，与 parent rigid body 可能解绑。
api-handle-rb-build = builder 链；rigid_body_builder_build 消费它并返回 RigidBodyMemHandle，后者由 world_insert_rigid_body 消费。
api-handle-col-build = 碰撞体 builder；collider_builder_build 返回 ColliderMemHandle，由 world_insert_collider 或 world_insert_collider_with_parent 消费。
api-handle-joint = 关节 builder；world_insert_impulse_joint 即使插入失败也会消费它，之后不要再销毁（只有空指针例外）。
api-handle-rtree = 批量剔除 R 树，用于 collider/query 的 broadphase。
api-handle-crbtree = 关节 / 碰撞对的 C-side 红黑树，用于 O(log n) 查询。
api-handle-cc = 角色控制器句柄，封装 capsule scan + 接触解算。
api-records-title = 扁平记录类型
api-records-lead = 全部 #[repr(C)] 平铺，Java/JNI/FFM 三端兼容写入。
api-record-vec3 = Vec3 — 三轴 f64，按 x/y/z 顺序。
api-record-quat = Quat — (i, j, k, w) 四元数，builder 会转轴角。
api-record-aabb = AabbDesc — min/max 包围盒，用于查询范围。
api-record-shape = ShapeDesc — shape_type + a/b/c/d 参数，覆盖球 / 长方体 / 胶囊 / 椎体等。
api-record-event = CollisionEventRecord / ContactForceEventRecord — 事件 ring buffer 载荷。
api-record-filter = QueryFilterDesc / InteractionGroupsDesc — 查询过滤位掩码。
api-error-title = 错误报告
api-error-lead = 线程局部错误码 + 消息，函数返回值一定要先检查。
api-error-note = 同一帧后续调用覆盖前次错误；读完最后立刻 last_error_clear() 才能判定下一次失败。
api-lifecycle-title = World 生命周期调用样例
api-stability-title = ABI 稳定性约定
api-stability-cbindgen = rigid_body.h 由 cbindgen 自动生成，跳过人手编辑是硬错。
api-stability-repr = 全部公共结构体强制 #[repr(C)]，字段顺序、对齐、填充固定。
api-stability-version = 版本协商走 mps-ffm 探针的 abi_version()；运行时的值与被编译依赖的值不一致时，调用方必须 abort。
api-stability-redline = 公式模块的 extern C 入口经 mps-ffm cdylib 发布；只有 mps-core 的 pub extern C fn 进入 rigid_body.h。C ABI 红线由 cargo build -p mps-core + 头文件 git diff 守护。
# ---- Footer ----
footer-text = MPS Motion Physics System v{ $version }
nav-group-overview = 概览
nav-group-core = mps-core
nav-group-cosmos = mps-cosmos
nav-group-formula = mps-formula
nav-group-jni = mps-jni
nav-group-ffm = mps-ffm

# ---- Shell UI (top bar, search, on-this-page rail, code frames) ----
ui-nav = 文档导航
ui-menu = 打开导航
ui-breadcrumb = 当前位置
ui-search = 搜索文档
ui-search-placeholder = 搜索章节、API、公式…
ui-search-hint = 输入关键词，↑↓ 选择，Enter 跳转
ui-search-results = %n% 条结果
ui-search-empty = 没有匹配的结果
ui-toc = 本页目录
ui-copy = 复制
ui-copied = 已复制
ui-code-text = 文本
ui-top = 回到顶部
ui-lang = 切换语言
# ---- 软体(Phase 0–21) ----
soft-tag = 软体
soft-title = 软体物理
soft-desc = XPBD / MassSpring 可变形体 —— 布料、四面体体积网格、体素地形,Phase 0–21 的 22 项能力升级,外加一条零 fork 的 FFI 安全线(Phase 22–25):接触力回读、单粒子冲量、AABB 回读、深拷贝、二进制状态序列化、逐粒子速度写入。

soft-overview-title = 概述
soft-overview-lead = 软体是一组质点,由距离约束(XPBD)和/或弹簧(MassSpring)连接,可外裹三角壳或四面体体积网格。
soft-overview-body = 每个软体拥有独立的重力向量、休眠标志，以及一组 XPBD 距离约束加 MassSpring 弹簧。求解器经 soft_body_configure_solver 按体切换 —— XPBD 用于刚性结构布料/肉体，MassSpring 用于弹性绳索/果冻。状态经 soft_body_read_* 批量调用读取；共享 Arena 只承载刚体与碰撞体。

soft-solver-title = 求解器
soft-solver-desc = 两套求解器共用同一质点缓冲；新建体默认 MassSpring，用 soft_body_configure_solver(world, id, solver_mode, iterations, compliance) 切换（距离约束与四面体约束需要 XPBD）。
soft-solver-li-1 = XPBD —— 刚性柔度距离约束,逐约束设定 compliance 与压缩;配合四面体体积守恒实现不可压肉体。
soft-solver-li-2 = MassSpring —— 胡克弹簧(soft_body_add_spring),逐弹簧刚度;绳索、布料、凝胶便宜又稳定。
soft-solver-li-3 = 逐约束拉伸柔度与压缩柔度（soft_body_set_distance_constraint_compliance / soft_body_set_distance_constraint_compression）加体级正交各向异性轴（soft_body_set_anisotropy）实现定向刚度。

soft-data-title = 数据模型
soft-data-desc = 软体是四个并行数组加两组约束，全部经 soft_body_read_* FFI 调用读回。
soft-data-li-1 = 质点 —— soft_body_add_particle(x, y, z, mass, pinned)；pinned 时忽略 mass 并令 inv_mass = 0；经 soft_body_read_particles 读取。
soft-data-li-2 = 四面体 —— soft_body_add_tetrahedron(a,b,c,d) 构体积网格;静止体积缓存用于守恒;经 soft_body_read_tetrahedra 读取。
soft-data-li-3 = 三角 —— soft_body_add_triangle(a,b,c) 构外壳;经 soft_body_read_triangles 读取。
soft-data-li-4 = 边 —— 弹簧与距离约束;经 soft_body_read_edges 读取。

soft-cap-title = 能力矩阵(Phase 0–21)
soft-cap-lead = 每张卡片对应工作区中一个真实的 soft_body_* FFI。Phase 22–25 另加零 fork 的 FFI 安全线；96 项接口还包含应力与静止长度读写、绳索与栅格构建器、Phase 27–34 材料模型，以及 soft_body_voxel_build / soft_body_voxel_dig 与 granular_link_voxel_dig。

soft-cap-01-title = 基础体与质点
soft-cap-01-desc = soft_body_create + soft_body_add_particle;自由或钉住的质点带独立 inv_mass。后续所有功能的地基。
soft-cap-02-title = 三角外壳
soft-cap-02-desc = soft_body_add_triangle 把 3 条结构边登记为距离约束;外壳驱动布料与表面接触。
soft-cap-03-title = 四面体体积网格
soft-cap-03-desc = soft_body_add_tetrahedron + soft_body_build_tetra_mesh 构建体积体；静止有符号体积被缓存，soft_body_set_volume_conservation 令网格不可压。
soft-cap-04-title = 弹簧(MassSpring)
soft-cap-04-desc = soft_body_add_spring + soft_body_set_spring_stiffness —— 胡克链接,用于绳索、布料、凝胶,刚度可调。
soft-cap-05-title = 距离约束
soft-cap-05-desc = soft_body_add_distance_constraint 带逐约束 compliance 与压缩;XPBD 结构骨架。
soft-cap-06-title = 布料与弯曲
soft-cap-06-desc = soft_body_add_bending 以对角距离约束提供抗弯，复用 XPBD 距离求解器，无新机制。
soft-cap-07-title = 风力场
soft-cap-07-desc = soft_body_apply_wind + soft_body_clear_wind —— 每个自由质点受到恒定风加速度与线性阻力（F = m·accel − m·drag·v）；没有 flag 变体。
soft-cap-08-title = 休眠诊断
soft-cap-08-desc = soft_body_is_sleeping / soft_body_sleep / soft_body_wake —— 持久岛屿休眠态让静止体退出求解。
soft-cap-09-title = 锚定刚体
soft-cap-09-desc = soft_body_attach_particle / soft_body_detach_particle 把质点绑到刚体(固定点、绳端、钉住的布角)。
soft-cap-10-title = 撕裂
soft-cap-10-desc = soft_body_set_tear_strain —— 距离约束应变超阈值即断裂,布料在载荷下撕裂。
soft-cap-11-title = 塑性
soft-cap-11-desc = soft_body_set_plasticity —— 约束保留一部分形变为永久偏移,软体凹陷并维持凹陷。
soft-cap-12-title = 充气
soft-cap-12-desc = soft_body_set_pressure —— 沿闭合三角壳每个自由质点的面法线施加压力 × 面积的外推力（气球、气囊、膀胱）。
soft-cap-13-title = 自碰撞
soft-cap-13-desc = soft_body_set_self_collision —— 中心距小于 2·radius 的自由质点互相推开；直接结构邻点被排除。
soft-cap-14-title = 软软碰撞
soft-cap-14-desc = soft_body_set_cross_collision —— 两个体都启用时，中心距小于 2·min(radius_a, radius_b) 的自由质点互相推开（堆叠、挤压）。
soft-cap-15-title = 独立重力
soft-cap-15-desc = soft_body_set_gravity —— 每个体带自己的重力向量,与世界给刚体的重力解耦。
soft-cap-16-title = 体积守恒
soft-cap-16-desc = soft_body_set_volume_conservation + soft_body_total_volume —— XPBD 约束维持四面体总体积(不可压肉体、水球)。
soft-cap-17-title = 黏连
soft-cap-17-desc = soft_body_set_cohesion —— 两个不同软体在 radius 内的自由质点黏在半径处，超过 break_distance 后黏结撕裂。
soft-cap-18-title = 结构阻尼
soft-cap-18-desc = soft_body_set_damping —— 速度比例阻尼抑制抖动,让体趋于静止。
soft-cap-19-title = 各向异性柔度
soft-cap-19-desc = soft_body_set_anisotropy —— 正交各向异性刚度轴按 nᵀ·diag(x,y,z)·n 缩小每条边的柔度，沿更硬轴的边更难拉伸。
soft-cap-20-title = 软软摩擦
soft-cap-20-desc = soft_body_set_self_collision_friction + soft_body_set_cross_collision_friction —— 自碰撞与跨体接触上的库伦切向阻尼(μ ∈ [0,1])。
soft-cap-21-title = 自适应四面体细分
soft-cap-21-desc = soft_body_subdivide_tetrahedra —— 最长边超阈值的四面体做重心 1→4 细分;子体积之和恰为父体积,体积守恒。
soft-cap-22-title = 读写 API
soft-cap-22-desc = soft_body_read_particles / _read_tetrahedra / _read_triangles / _read_edges + soft_body_get_particle —— 完整体状态经批量 FFI 调用读回，而非共享 Arena。

soft-p25-title = FFI 安全线(Phase 22–25)
soft-p25-lead = 六个纯 mps-core 增量 —— 每个都直接遍历 SoftBody 的 pub 字段,无一改动 rapier3d fork。暴露状态回读、克隆、二进制(反)序列化与直接速度写入,支撑存档/读档、回放、联网软体快照。
soft-p25-1-title = 接触力回读
soft-p25-1-desc = soft_body_read_contact_force —— 每个自由质点的合接触力，对其代理碰撞体上的所有活跃接触对求和。用于抓握/挤压力的只读诊断。
soft-p25-2-title = 单粒子冲量
soft-p25-2-desc = soft_body_apply_particle_impulse —— p.vel += J·inv_mass;钉住(inv_mass==0)为空操作。踢单个节点而不重建体。
soft-p25-3-title = AABB / 质心回读
soft-p25-3-desc = soft_body_read_aabb —— 由质点位置算最小/最大角与质心;任一输出指针可传 null 跳过。
soft-p25-4-title = 深拷贝
soft-p25-4-desc = soft_body_clone —— SoftBody::clone 到新 id 且 collide=false,副本独立自积分、绝不共享源代理。
soft-p25-5-title = 二进制状态存/取
soft-p25-5-desc = soft_body_state_size + soft_body_save_state + soft_body_restore_state —— 手写小端字节块覆盖全部 pub 字段(Option/enum/RigidBodyHandle 经 into_raw_parts 打包)。坏 magic/版本/截断返回 FALSE 且不残留半体。
soft-p25-6-title = 逐粒子速度写入
soft-p25-6-desc = soft_body_set_particle_velocity —— 覆盖 particle.vel;钉住/越界/未知 id 返回 FALSE。是 soft_body_get_particle 的写入对偶。

soft-p25-map-title = Phase 25 FFI ↔ JNI(零 fork,仅 mps-core)
soft-p25-map-note = 每个 C FFI 与 Java JNI 方法一一对应。八个都是纯 mps-core 增量，绝不改动 rapier3d fork。返回/守卫列给出成功类型与失败路径。
soft-p25-map-body = FFI                                      JNI                               ret / guard
  soft_body_read_contact_force        softBodyReadContactForce        u32 count / bad id -> 0
  soft_body_apply_particle_impulse     softBodyApplyParticleImpulse     bool / pinned skip, bad id -> false
  soft_body_read_aabb                  softBodyReadAabb                 bool / null out ptr ok
  soft_body_clone                      softBodyClone                    u32 new id / fail -> u32::MAX
  soft_body_state_size                 softBodyStateSize                u32 bytes / fail -> u32::MAX
  soft_body_save_state                 softBodySaveState                bool / small buf -> false
  soft_body_restore_state              softBodyRestoreState             bool / bad magic -> false
  soft_body_set_particle_velocity      softBodySetParticleVelocity      bool / pinned|oob|bad id -> false

soft-api-title = FFI 接口面
soft-api-desc = 软体子系统在 C FFI、Java JNI、集成测试三方对称暴露。
soft-api-stat-ffi = C FFI 函数
soft-api-stat-jni = JNI 方法
soft-api-stat-tests = 集成测试

# ---- Cosmos sub-pages (Plan D split) ----
cosmos-land-title = 特性分页
cosmos-land-lead = Cosmos 拆成六个能力分页 —— 点进去看每个分类背后的真实函数与 FFI。
nav-cosmos-world = 世界与天体
nav-cosmos-gravity = 重力与 n 体
nav-cosmos-integrator = 积分器
nav-cosmos-orbit = 轨道与诊断
nav-cosmos-flight = 飞行与摄动
nav-cosmos-arena = Arena 与 JNI
nav-moons = 天然卫星
cw-tag = // mps-cosmos
cw-title = 世界与天体
cw-desc = CosmosWorld —— 独立的轨道尺度世界,与 mps-core 的 Rapier World 分离。
cw-overview-title = 概述
cw-overview-lead = 一个 CosmosWorld 拥有自己的积分域:可选的中心天体、太阳位置,以及你登记的天体。
cw-overview-body = 与 mps-core 不同,这里没有刚体接触求解器 —— CosmosWorld 仅靠重力 + 积分器推进天体。天体可逐个插入(cosmos_world_insert_body)或作为引力源插入(cosmos_world_insert_body_as_gravity_source),太阳/中心天体经 cosmos_world_set_sun_position / cosmos_world_set_central_body 配置。
cw-bodies-title = 天体编目
cw-bodies-desc = cosmos_world_add_celestial 按 id(0=太阳..9=海王星)把 DE441 天体登记为引力源,cosmos_world_add_moon 对 30 颗天然卫星做同样的事;新建的 CosmosWorld 没有任何天体引力源,初始化时不会预载。
cw-batch-title = n-body 引力源登记
cw-batch-desc = cosmos_world_add_n_body 把一个已插入的体(句柄 + 以 kg 计的质量)登记为 n-body 互引力点源;它不是批量插入。批量读回走 Arena 上的 cosmosWorldDynamicBodySnapshot。
cw-ffi-title = C FFI 接口面
cw-ffi-desc = 世界层暴露 create / build / insert / step 生命周期。
cw-ffi-1 = cosmos_world_create / cosmos_world_destroy —— 拥有轨道世界。
cw-ffi-2 = cosmos_satellite_builder / cosmos_fixed_body_builder —— 航天器或固定(天体)体。
cw-ffi-3 = cosmos_builder_set_gravity_scale / cosmos_builder_set_linear_damping / cosmos_builder_set_angular_damping / cosmos_builder_lock_translations —— 体参数。
cw-ffi-4 = cosmos_world_insert_body / cosmos_world_insert_body_as_gravity_source —— 加入世界。
cw-ffi-5 = cosmos_world_set_central_body / cosmos_world_set_sun_position / cosmos_world_set_perturbation —— 域配置。
cw-ffi-6 = cosmos_world_step / cosmos_world_step_n —— 推进一帧或 N 帧。
cg-tag = // mps-cosmos
cg-title = 重力与 n 体
cg-desc = 自适应天体引力(椭球、球谐、J2-J6 带谐、点质量)、两两 n-body 互引力,以及 SIMD 远场单极路径。
cg-overview-title = 概述
cg-overview-lead = 每一帧对全部已登记的 n-body 引力源计算 GM·m/r² —— CosmosWorld 的标志性特征。
cg-overview-body = celestial_acceleration 按 r/R 选择模型:小于 2R 且扁率非零时用椭球,2R 到 10R 且阶数不低于 2 时用球谐,10R 到 100R 用 J2-J6 带谐,超过 100R 用点质量加 J2。gravity.rs 还提供 point_mass_acceleration、带 monopole / irregular 近场规则(NEAR_FIELD_FACTOR 乘包围半径)的两两 n_body_acceleration 求和,以及 gm_from_mass;n_body_acceleration_reduce 与 far_field_monopole_simd 位于 integrator.rs,中心天体的 1PN/2PN 项也在该模块的 total_acceleration 中施加。
cg-fn-title = 函数
cg-fn-desc = 纯函数;天体引力与 n-body 引力位于 gravity.rs,并行归约与 SIMD 远场位于 integrator.rs。
cg-fn-1 = point_mass_acceleration / celestial_acceleration —— 来自单个引力源的加速度。
cg-fn-2 = n_body_acceleration(gravity.rs)/ n_body_acceleration_reduce(integrator.rs)—— 所有引力源的两两互引力。
cg-fn-3 = far_field_monopole_simd(integrator.rs)—— 远场 SIMD 单极求和。
cg-fn-4 = gm_from_mass —— 由质量经引力常数得 GM。
cg-fn-5 = NBodySource::monopole / irregular / near_field_threshold —— 构造纯点源或延展质量分布,并给出近场半径。
cg-ffi-title = 引力源 FFI
cg-ffi-desc = cosmos_world_insert_body_as_gravity_source 插入 builder 并把其质量登记为 n-body 引力源,使它吸引其他体;普通 cosmos_world_insert_body 只插入、不登记引力。cosmos_hill_radius_for(轨道页)给出影响球半径。
ci-tag = // mps-cosmos
ci-title = 积分器
ci-desc = 六种可选积分模式:RapierForce、速度 Verlet、Yoshida4(四阶,Rust 默认)、ForestRuth8(八阶),以及 Yoshida4Kahan / ForestRuth8Kahan。
ci-overview-title = 概述
ci-overview-lead = CosmosWorld 提供六种 OrbitIntegration 模式;Rust 的 CosmosWorldConfig 默认 Yoshida4(四阶辛积分),C 入口 cosmos_world_create 通过 orbit_integration 显式选择(0 = RapierForce,1 = Verlet,2 = Yoshida4,3 = Yoshida4Kahan,4 = ForestRuth8,5 = ForestRuth8Kahan)。
ci-overview-body = integrator.rs 以 verlet_step 作为 Verlet 基线;explicit_highorder_step / advance_highorder 运行 Yoshida4(三级,四阶)与 ForestRuth8(15 级 McLachlan,八阶);explicit_highorder_kahan_step / advance_highorder_kahan 加入 Kahan 补偿的位置/速度累加,用于长弧。total_acceleration 把天体引力、n-body 与摄动合成一个向量,并施加中心天体的 1PN/2PN 修正;snapshot_source_positions 缓存引力源位置。
ci-fn-title = 函数
ci-fn-desc = integrator.rs 中的步进器族。
ci-fn-1 = verlet_step —— 基线速度 Verlet 推进。
ci-fn-2 = explicit_highorder_step / advance_highorder —— Yoshida4(四阶)与 ForestRuth8(八阶)辛步进。
ci-fn-3 = explicit_highorder_kahan_step / advance_highorder_kahan —— 上述高阶积分加 Kahan 补偿累加,长弧低漂移。
ci-fn-4 = total_acceleration —— 天体引力、n-body 与摄动求和,并含中心天体的 1PN/2PN 修正。
ci-fn-5 = snapshot_source_positions —— 缓存引力源位置供远场。
ci-toggle-title = 并行与 SIMD 开关
ci-toggle-desc = 仅当引力源不少于 8 个且体不多于 64 个时,nb_parallel_for_workload 才开启内层并行两两归约,COSMOS_NB_PARALLEL=1/0 可强制开/关;ff_simd_enabled 选择 SIMD 远场单极,除设置 COSMOS_FARFIELD_SIMD=0 外默认开启。两条路径都与串行路径逐位一致。
co-tag = // mps-cosmos
co-title = 轨道与诊断
co-desc = 六根数转换、Hill 半径、平均运动、偏心率向量、Kozai 周期,以及状态快照。
co-overview-title = 概述
co-overview-lead = orbit.rs 把状态向量转成经典根数,反向由 mps_formula::spaceflight::kepler 的 elements_to_state 完成;orbit_diagnostics.rs 暴露监控漂移的诊断量。
co-overview-body = orbit.rs 的 elements_of 把状态向量转为开普勒根数。orbit_diagnostics.rs 增加 mean_motion、mean_motion_ratio、eccentricity_vector,以及 kozai_period(Kozai–Lidov 周期),四者各有 C ABI(cosmos_mean_motion 等)。cosmos_hill_radius_for 给出一个体的 Hill 影响球半径。状态快照(cosmos_world_dynamic_body_snapshot / _count)一次调用写出每个动态体的句柄与位姿,无需逐体 JNI。
co-fn-title = 函数
co-fn-desc = 根数与诊断辅助函数。
co-fn-1 = 状态向量 → 六根数(orbit.rs 的 elements_of);反向 elements_to_state 在 mps_formula::spaceflight::kepler。
co-fn-2 = cosmos_hill_radius_for —— 一个体的 Hill 球半径。
co-fn-3 = mean_motion / mean_motion_ratio —— 轨道角速率与共振比。
co-fn-4 = eccentricity_vector —— 轨道形状/朝向。
co-fn-5 = kozai_period —— Kozai–Lidov 振荡周期。
co-snap-title = 状态快照
co-snap-desc = cosmos_world_dynamic_body_snapshot_count + cosmos_world_dynamic_body_snapshot 一次调用把每个动态体的句柄与位姿(pos3 + quat4,每个体 7 个 f64)写进调用方缓冲区,不经过 Arena,用于漂移监控与绘图。
cf-tag = // mps-cosmos
cf-title = 飞行与摄动
cf-desc = 旋翼机六自由度动力学、状态化飞行控制器、配平、纵向稳定性、有限推力与推进剂,以及环境摄动。
cf-dyn-title = 飞行动力学
cf-dyn-lead = flight/dynamics.rs —— 旋翼 + 大气 + 重力的六自由度力与力矩合成,单步半隐式欧拉推进。
cf-dyn-desc = total_forces_and_moments 与 simulate_one_step 推进一个旋翼机刚体;RigidBodyState::from_body 从刚体取状态,linvel_body 给出体系线速度;flat_plate_area 给出等效平板面积,default_airfoil 给出旋翼线性翼型;FlightControls::valid 校验输入;rocket_burn_step 与 apply_burn_to_state 计算推进剂消耗与速度增量。
cf-trim-title = 配平
cf-trim-desc = flight/trim.rs —— hover_target / level_flight_target 定义目标平衡;Trimmer 用 Newton–Raphson(中心差分雅可比)求解总距与横向周期变距(悬停),或总距 + 纵向周期变距 + 油门(平飞)。
cf-stab-title = 稳定性
cf-stab-desc = flight/stability.rs —— linearize 构建状态矩阵;longitudinal_modes / longitudinal_submatrix 暴露短周期/长周期模态;power_iteration 求主特征值。
cf-pert-title = 摄动
cf-pert-desc = perturbation/* —— 大气阻力、太阳光压、太阳风动压、潮汐力矩与动摩擦(复用 mps_formula::spaceflight 与 heliophysics),在步进时注入;密度入口按中心天体选择 US76 或行星模型,可叠加空间天气。
ca-tag = // mps-cosmos
ca-title = Arena 与 JNI
ca-desc = Cosmos 自带 SharedArena(COSMAREN)—— mps-core shared_arena 的轨道尺度孪生体。
ca-overview-title = 概述
ca-overview-lead = Java 经 DirectByteBuffer 读写天体状态,无需逐体 JNI 调用。
ca-overview-body = arena.rs 持有一个 seqlock 守护的体槽;ffi.rs 暴露地址与大小,Java 将其映射为 DirectByteBuffer。这镜像 mps-core 的 arena 桥,但按轨道天体尺寸定制。COSMAREN 布局版本 5(COSMOS_ARENA_VERSION):128 字节头、256 字节体槽;frame_generation 在头部偏移 112,体槽 flags 在偏移 152(bit0 = changed);命令槽 64 字节,cmd_write 在头部偏移 44。超过 1 GiB 时按段映射。cosmos_world_get_shared_arena_address / _size 平行 worldGetArenaDirectByteBuffer。
ca-ffi-title = Arena FFI
ca-ffi-desc = 创建 / 销毁 / 查询共享 Arena。
ca-ffi-1 = cosmos_world_create_shared_arena / cosmos_world_destroy_shared_arena —— 拥有 Arena。
ca-ffi-2 = cosmos_world_get_shared_arena_address / cosmos_world_get_shared_arena_size —— 映射到 Java。
ca-ffi-3 = cosmos_world_dynamic_body_snapshot(_count) —— 一次调用拷贝动态体的句柄与位姿(每个体 7 个 f64),不经过 Arena。
ca-jni-title = JNI 批量 API
ca-jni-desc = mps-jni 暴露 cosmosWorld* 方法;批量状态读回经 cosmosWorldDynamicBodySnapshot / cosmosWorldDynamicBodySnapshotCount 一次写入 Java 侧分配的直接内存指针(每个体 7 个 f64),无逐体 JNI,也不经过 Arena。

# ---- Cosmos sub-page FFI<->JNI maps ----
cw-map-title = FFI <-> JNI  (src: 实现模块)
cw-map-note = C FFI(snake_case)与 Java JNI(camelCase)一一对应;builder 插入后所有权转移给世界。src 列标注 mps-cosmos 中的真实实现模块。
cw-map-body = FFI                                   JNI                          src
  cosmos_world_create                  cosmosWorldCreate            world.rs
  cosmos_world_destroy                 cosmosWorldDestroy           world.rs
  cosmos_satellite_builder            cosmosSatelliteBuilder       bodies.rs
  cosmos_fixed_body_builder           cosmosFixedBodyBuilder       bodies.rs
  cosmos_builder_set_gravity_scale     cosmosBuilderSetGravityScale bodies.rs
  cosmos_builder_set_linear_damping    cosmosBuilderSetLinearDamping bodies.rs
  cosmos_builder_set_angular_damping   cosmosBuilderSetAngularDamping bodies.rs
  cosmos_builder_lock_translations     cosmosBuilderLockTranslations bodies.rs
  cosmos_world_insert_body             cosmosWorldInsertBody        world.rs
  cosmos_world_insert_body_as_gravity_source cosmosWorldInsertBodyAsGravitySource world.rs + gravity.rs
  cosmos_world_set_central_body        cosmosWorldSetCentralBody    world.rs
  cosmos_world_set_sun_position        cosmosWorldSetSunPosition    world.rs
  cosmos_world_set_perturbation        cosmosWorldSetPerturbation   world.rs + perturbation/
  cosmos_world_step                    cosmosWorldStep              world.rs -> integrator.rs
  cosmos_world_step_n                  cosmosWorldStepN             world.rs -> integrator.rs
  cosmos_world_add_celestial          cosmosWorldAddCelestial       world.rs + gravity.rs
  cosmos_world_add_n_body              cosmosWorldAddNBody          world.rs + gravity.rs
cg-map-title = FFI <-> JNI  (src: 实现模块)
cg-map-note = 本层唯一 FFI 是引力源注册;加速度函数在 cosmosWorldStep 内部调用。src 列标注其所在模块。
cg-map-body = FFI                                                       JNI  src
  cosmos_world_insert_body_as_gravity_source  cosmosWorldInsertBodyAsGravitySource  world.rs -> gravity.rs
  # point_mass_acceleration / n_body_acceleration_reduce / far_field_monopole_simd
  #   在 cosmosWorldStep 内部调用 —— 实现于 gravity.rs + integrator.rs,无独立 FFI/JNI。
ci-map-title = FFI <-> JNI  (src: 实现模块)
ci-map-note = 本层唯一 FFI 是步进;步进器族由 orbit_integration / verlet_substeps 内部选择。src 列标注其所在模块。
ci-map-body = FFI                          JNI                 src
  cosmos_world_step    cosmosWorldStep    world.rs -> integrator.rs
  cosmos_world_step_n  cosmosWorldStepN  world.rs -> integrator.rs
  # verlet_step / explicit_highorder_step / advance_highorder_kahan
  #   位于 integrator.rs,按 orbit_integration + verlet_substeps 选择,无独立 JNI。
co-map-title = FFI <-> JNI  (src: 实现模块)
co-map-note = Hill 半径由 world.rs 的 hill_radius_for 实现,cosmos_hill_radius_for 与 cosmosHillRadiusFor 一一对应;四个诊断量也各有 FFI 与 JNI(带 out 地址)。快照是 ffi.rs 的批量拷贝,不经过 Arena。
co-map-body = FFI                                                   JNI  src
  cosmos_hill_radius_for                    cosmosHillRadiusFor                    ffi.rs -> world.rs
  cosmos_mean_motion                        cosmosMeanMotion                       ffi.rs -> orbit_diagnostics.rs
  cosmos_mean_motion_ratio                  cosmosMeanMotionRatio                  ffi.rs -> orbit_diagnostics.rs
  cosmos_eccentricity_vector                cosmosEccentricityVector               ffi.rs -> orbit_diagnostics.rs
  cosmos_kozai_period                       cosmosKozaiPeriod                      ffi.rs -> orbit_diagnostics.rs
  cosmos_hohmann_departure_velocity         (仅 FFI)                               ffi.rs -> orbit.rs
  cosmos_world_dynamic_body_snapshot        cosmosWorldDynamicBodySnapshot         ffi.rs
  cosmos_world_dynamic_body_snapshot_count  cosmosWorldDynamicBodySnapshotCount    ffi.rs
  # elements_of 只在 Rust 内使用;快照直接写调用方缓冲区,不经过 Arena。
cf-map-title = FFI <-> JNI  (src: 实现模块)
cf-map-note = 飞行控制器有独立的 C ABI(cosmos_flight_*),其中生命周期与主惯量另有 JNI,求值 / 步进 / 配平只有 FFI;perturbation/* 没有独立 FFI/JNI,其力在 cosmosWorldStep 内注入。src 列标注其所在模块。
cf-map-body = FFI                                        JNI  src
  cosmos_flight_controller_create          cosmosFlightControllerCreate        world.rs -> flight/controller.rs
  cosmos_flight_controller_destroy         cosmosFlightControllerDestroy       world.rs -> flight/controller.rs
  cosmos_flight_controller_exists          cosmosFlightControllerExists        world.rs -> flight/controller.rs
  cosmos_flight_set_principal_inertia      cosmosFlightSetPrincipalInertia     world.rs -> flight/controller.rs
  cosmos_flight_clear_principal_inertia    cosmosFlightClearPrincipalInertia   world.rs -> flight/controller.rs
  cosmos_flight_principal_inertia_out      cosmosFlightPrincipalInertiaOut     world.rs -> flight/controller.rs
  cosmos_flight_set_controls               (仅 FFI)                            world.rs -> flight/controller.rs
  cosmos_flight_controls_out               (仅 FFI)                            world.rs -> flight/controller.rs
  cosmos_flight_evaluate                   (仅 FFI)                            world.rs -> flight/controller.rs
  cosmos_flight_step                       (仅 FFI)                            world.rs -> flight/controller.rs
  cosmos_flight_trim_hover                 (仅 FFI)                            world.rs -> flight/trim.rs
  cosmos_flight_trim_level                 (仅 FFI)                            world.rs -> flight/trim.rs
  cosmos_rocket_burn_step                  (仅 FFI)                            ffi.rs -> flight/dynamics.rs
  cosmos_apply_body_burn                   (仅 FFI)                            world.rs -> flight/dynamics.rs
  # perturbation/* 无独立 FFI/JNI;力在 cosmosWorldStep 内注入。
ca-map-title = FFI <-> JNI  (src: 实现模块)
ca-map-note = Arena 把地址 / 大小(以及分段访问器)作为 DirectByteBuffer 暴露给 Java;快照是独立的批量拷贝路径,不走 Arena。
ca-map-body = FFI                                              JNI                              src
  cosmos_world_create_shared_arena     cosmosWorldCreateSharedArena     world.rs -> arena.rs
  cosmos_world_destroy_shared_arena    cosmosWorldDestroySharedArena    world.rs -> arena.rs
  cosmos_world_get_shared_arena_address cosmosWorldGetSharedArenaAddress arena.rs
  cosmos_world_get_shared_arena_size     cosmosWorldGetSharedArenaSize     arena.rs
  cosmos_world_get_shared_arena_rejected_commands  (仅 FFI)                arena.rs
  cosmos_world_get_shared_arena_segment_count        cosmosWorldGetSharedArenaSegmentCount        arena.rs -> mps_arena::segments
  cosmos_world_get_shared_arena_segment_address      cosmosWorldGetSharedArenaSegmentAddress      arena.rs -> mps_arena::segments
  cosmos_world_get_shared_arena_segment_size         cosmosWorldGetSharedArenaSegmentSize         arena.rs -> mps_arena::segments
  cosmos_world_get_shared_arena_segment_logical_start cosmosWorldGetSharedArenaSegmentLogicalStart arena.rs -> mps_arena::segments
  cosmos_world_get_shared_arena_segment_body_base    cosmosWorldGetSharedArenaSegmentBodyBase    arena.rs -> mps_arena::segments
  cosmos_world_get_shared_arena_segment_body_capacity cosmosWorldGetSharedArenaSegmentBodyCapacity arena.rs -> mps_arena::segments
  cosmos_world_get_shared_arena_segment_handle_base  cosmosWorldGetSharedArenaSegmentHandleBase  arena.rs -> mps_arena::segments
  cosmos_world_get_shared_arena_segment_handle_capacity cosmosWorldGetSharedArenaSegmentHandleCapacity arena.rs -> mps_arena::segments
  cosmos_world_dynamic_body_snapshot        cosmosWorldDynamicBodySnapshot       ffi.rs
  cosmos_world_dynamic_body_snapshot_count  cosmosWorldDynamicBodySnapshotCount  ffi.rs

moons-title = 天然卫星(月球)
moons-desc = 主行星 { $count } 颗规则卫星的精度数据,预埋于 `mps_formula::celestial_data::MOONS`(NASA Planetary Fact Sheet / JPL)。
moons-catalog-title = 卫星目录
moons-catalog-lead = 每颗卫星作为点质量重力源。GM 单位 10^9 m3/s2,半径与半长轴单位 km,轨道周期单位天(逆行轨道取绝对值)。
moons-source-note = 数据来源:NASA Planetary Fact Sheet、JPL。不规则内卫星偏心率较小,数值为平均轨道根数。
moons-col-planet = 母行星
moons-col-name = 卫星
moons-col-gm = GM (10^9 m3/s2)
moons-col-radius = 半径 (km)
moons-col-sma = 半长轴 (km)
moons-col-period = 周期 (天)
moons-ffi-title = 将卫星注入 CosmosWorld
moons-ffi-lead = 卫星经 `add_moon` 复用天体重力设施:把 `Moon` 转为 `CelestialBody`(max_degree=0、无球谐)并注册为重力源。
moons-ffi-body = cosmos_world_add_moon(world: *mut CosmosWorld, moon_index: i32) -> i32
    // moon_index = MOONS 下标;返回源索引或 -1(越界 / 空世界)
    let idx = cosmos_world_add_moon(world, 0); // 地球的月球
# character_body / sensor_zone / vehicle_controller (Phase 3c/3d/3e)
nav-character-body = 角色体
char-tag = 新增体类型
char-title = 角色体
char-desc = 用运动学角色控制器驱动一个基于运动学位置的刚体 - 行走、滑动、跨台阶，且不会穿模。
char-overview-title = 概览
char-overview-lead = 角色体封装了 rapier 的 KinematicCharacterController 与一个运动学刚体。
char-overview-body = 你用形状加平移创建角色，然后每一步以期望平移调用 character_body_move。控制器对世界做形状投射来解析碰撞、斜坡与台阶，结果写回运动学刚体。
char-api-title = C ABI
char-api-desc = 二十个入口覆盖创建、步进、调参、位置读回与销毁。
char-cap-title = 能力
char-cap-lead = 角色体开箱即得的能力。
char-cap-01-title = 防穿透移动
char-cap-01-desc = 基于 shape_cast 的解析使角色永远不会穿墙或穿地。
char-cap-02-title = 着地检测
char-cap-02-desc = character_body_move 返回 EffectiveCharacterMovement，含解析后的平移与 grounded 标志。
char-cap-03-title = 无自碰撞
char-cap-03-desc = 角色自身的 collider 由查询过滤器从形状投射中排除，因此不会打到自己。
char-cap-04-title = 可开关的推动
char-cap-04-desc = set_apply_impulses_to_dynamic_bodies 可关闭动量传递, 让角色穿过动力学刚体而不推开它们。
char-col-title = 碰撞回读与地形重力
char-col-lead = 查看角色撞到了什么，并加入基于坡度/地形的自由落体。
char-col-body = character_body_move 把最近一次 move 的接触存进一份随步替换的列表。用 collision_count + get_collision 读回（每条记录给出 collider 句柄、碰撞法线与剩余位移）。move_with_terrain 会把世界里注册的地形重力加速度叠加到期望位移上，让角色像在 Minecraft 地形碰撞体上一样顺坡下滑。
char-col-01-title = 碰撞枚举
char-col-01-desc = collision_count 返回上一次 move 捕获到的接触数；get_collision(index) 单条读出，无需复制整个缓冲区。
char-col-02-title = 地形感知移动
char-col-02-desc = move_with_terrain 把地形重力源并入期望位移；未注册任何源时与 move 逐位一致。
char-col-03-title = 推动动态体
char-col-03-desc = solve_impulses 把所接触的动力学刚体推向角色的预期速度(由受阻位移得出), 从而真正把箱子和其他刚体推开。
nav-sensor-zone = 传感器触发区
sensor-tag = 新增体类型
sensor-title = 传感器触发区
sensor-desc = 一个用于轮询重叠的传感器 collider - 不参与物理响应，只产生触发事件。第四种体。
sensor-overview-title = 概览
sensor-overview-lead = 传感器触发区由一个传感器 collider 加一个重叠缓存组成。
sensor-overview-body = 每步之后调用 sensor_zone_poll，经 broad-phase 查询管线将区域形状与所有世界 collider 求交。重叠的 collider 成为该区域的实时 current 集合（每次 poll 重算），区域被标记为曾触发。
sensor-api-title = C ABI
sensor-api-desc = 十三个入口覆盖创建、轮询、接触枚举、位姿控制与销毁。
sensor-cap-title = 能力
sensor-cap-lead = 传感器触发区提供的功能。
sensor-cap-01-title = 重叠检测
sensor-cap-01-desc = poll 经 broad-phase 查询管线的 intersect_shape 计算实时重叠 collider 集合。
sensor-cap-02-title = 粘滞触发标志
sensor-cap-02-desc = is_triggered 一旦发生过任意重叠就保持为真，便于检测事件边沿。
sensor-cap-03-title = 可移动且可开关
sensor-cap-03-desc = set_translation 移动区域，set_enabled 在不重建的情况下开关。
sensor-cap-04-title = 上升沿触发
sensor-cap-04-desc = set_edge 把 is_triggered 切到边沿模式：仅在重叠首次出现的那次 poll 触发，之后保持 false，直到区域被清空并再次进入。
sensor-cap-05-title = 消费与清除
sensor-cap-05-desc = sensor_zone_consume 读后清除一次性边沿锁存(每次进入仅 TRUE 一次); sensor_zone_clear 重新布防。零 fork。
nav-vehicle-controller = 载具控制器
nav-force-queue = 力队列
veh-tag = 新增体类型
veh-title = 射线载具控制器
veh-desc = 用 rapier 的射线载具控制器驱动一个动态底盘刚体 - 悬挂、轮子、引擎力与转向。第五种体。
veh-overview-title = 概览
veh-overview-lead = 载具控制器拥有一个动态底盘刚体，外加 rapier 的 DynamicRayCastVehicleController。
veh-overview-body = 你用形状加平移创建底盘，添加轮子，然后在每次 world_step 之后以 dt 调用 vehicle_controller_update。控制器向地面投射轮子射线，将悬挂与牵引力作用到底盘；该调用要排在 step 之后，因为它查询的正是这次 step 刚重建的 broad-phase 管线。
veh-api-title = C ABI
veh-api-desc = 十二个入口覆盖创建、轮子配置、力或转向或刹车、步进、读回与销毁。
veh-cap-title = 能力
veh-cap-lead = 载具控制器提供的功能。
veh-cap-01-title = 射线悬挂
veh-cap-01-desc = 每个轮子是对地面的一条射线；悬挂刚度、压缩、阻尼与行程均可逐轮调参。
veh-cap-02-title = 驱动与转向
veh-cap-02-desc = set_engine_force 沿前向轴驱动轮子；set_steering 与 set_brake 控制方向与抓地。
veh-cap-03-title = 着地遥测
veh-cap-03-desc = wheel_on_ground 与 wheel_contact_normal 报告逐轮接触，便于构建牵引逻辑。

# ── Character Body: Minecraft 风格调参 (Phase 3c 批次新增)
char-mc-title = Minecraft 风格调参
char-mc-lead = Minecraft 系模块在角色控制器里塞的所有旋钮，这里都暴露成一行 setter，与 Mojang 的 KinematicCharacterController 镜像兼容。
char-mc-01-title = 上方向与偏移
char-mc-01-desc = set_up 为非 Y 轴朝上世界旋转控制器；set_offset_absolute 以米为单位设置控制器的皮肤偏移，set_offset_relative 则按形状尺寸的比例设置。
char-mc-02-title = 自动上台阶
char-mc-02-desc = set_autostep 开关爬楼梯/台阶，可配最大高度、最小宽度，include-dynamic 标志让角色也能登上移动平台。
char-mc-03-title = 贴地
char-mc-03-desc = set_snap_to_ground 在可配距离内把控制器吸附到斜坡与台阶，避免卡在竖直接缝处悬空。
char-mc-04-title = 坡度限制与滑动
char-mc-04-desc = set_slope_angles 夹住最大可爬角和最小滑动角；set_slide 让控制器沿爬不上去的坡滑下。is_grounded / is_on_ground / is_sliding_down_slope 读取上一帧运动结果。
char-mc-note = is_on_ground 是混合版 Minecraft 跳跃门：接地「或」正在顺坡下滑，且尚未上升（translation.y > 0.05）。is_grounded 跟踪 rapier 原始接地标志；做跳跃系统时两个都要读。

nav-changelog = 更新日志
changelog-tag = 路线图
changelog-title = 更新日志
changelog-desc = 下面每一项能力都有真实提交支撑：{ $jni } 个 JNI 绑定覆盖 { $ffi } 个 C ABI 函数，由 { $tests } 个集成测试驱动——没有空想部分。
changelog-grid-title = 能力里程碑
changelog-grid-lead = 本 workspace 已从薄薄的 Rapier 封装，成长为完整的体类型 + 控制器工具箱。每张卡片都是一个真实落地的阶段。
changelog-c1-title = 软体（Phase 3）
changelog-c1-desc = rope / grid / SPH 流体 FFI、蒙皮 + 骨骼绑定、经 proxy collider 隔离的软体-软体碰撞，以及流体-刚体耦合让 SPH 粒子被地形挡住堆叠。
changelog-c2-title = 体类型（Phase 3c-e）
changelog-c2-desc = character_body、sensor_zone、射线载具控制器——各自有独立的 C ABI 面与对应的 JNI 绑定。
changelog-c3-title = 角色手感（Minecraft）
changelog-c3-desc = 自动上台阶 / 贴地 / 坡度夹制 / 滑动，外加混合版 is_on_ground 跳跃门，为方块世界移动手感调参。
changelog-c4-title = 传感器上升沿触发
changelog-c4-desc = 上升沿锁存 + consume / clear，一次触发后干净复位——不再重复触发。
changelog-c5-title = WorldHandle JNI 对齐
changelog-c5-desc = 全量 FFI↔JNI 审计闭合缺口：WorldHandle FFI 家族补齐了对应 JNI，含几何相交族（capsule / ssv / ellipsoid / prism / cylinder / spherical-shell / neural-bounds）。
changelog-c6-title = 查询面
changelog-c6-desc = sphere / obb / aabb / voxel / ray / point 投射，外加新的几何形状扫掠，全部可过滤、可批量。
changelog-c7-title = 自然灾害与火山
changelog-c7-desc = 台风 / 龙卷风 / 冰雹 disaster_* FFI 与火山喷发 volcano_* FFI：烟柱流场、火山弹弹射、刚体加热与渐进熔化，JNI 18 个方法与文档页同步上线。
changelog-total-title = 当前规模
changelog-total-lead = 来自 workspace 的实时数字：{ $jni } 个 JNI 方法，{ $ffi } 个 C ABI 函数，{ $tests } 个集成测试。
changelog-stat-jni = JNI 方法
changelog-stat-ffi = C ABI 函数
changelog-stat-tests = 集成测试

# ---- Force Queue page ----
force-queue-tag = // MPS
force-queue-title = 零拷贝力队列
force-queue-desc = 用于 Java 到 Rust 力施加的共享内存无锁队列 — 单生产者（Java），单消费者（宿主在 world_step 之前调用的原生 rigid_body_consume_force_queue）。热路径零 JNI 开销；力通过 DirectByteBuffer 支撑的环形缓冲流动。

force-queue-overview-title = 概览
force-queue-overview-lead = 力队列通过将所有力批量写入单个共享内存环形缓冲区，由 Java 写入、Rust 每帧消费一次，消除了逐力 JNI 调用。
force-queue-overview-body = Java 在 JNI 侧或 FFM 侧分配队列，将 body_id + force[3]（+ 可选 torque[3]）写入槽位，置位 bitmap 位，推进 head。宿主在 world_step 之前每帧调用一次 rigid_body_consume_force_queue，它消费 [tail, head)，把力施加给 Rapier 刚体，清除位，推进 tail。热路径零 JNI。

force-queue-layout-title = 内存布局
force-queue-layout-desc = 队列是单块连续分配，包含三个区域：
force-queue-layout-diagram = ForceQueueHeader (64 字节, #[repr(C, align(64))])
    +----------+----------+----------+----------+--------+-----------+
    | capacity | head     | tail     |generation| stride |  flags    |
    |  u64     |  u64     |  u64     |   u64    |  u32   |   u32     |
    +----------+----------+----------+----------+--------+-----------+
    Bitmap: (capacity + 63) / 64  x  u64  (每槽 1 位)
    Payload: capacity x stride x 8 字节 (每分量 f64)
    stride: 6 (body_id + force[3])  或  7 (body_id + force[3] + torque[3])
force-queue-layout-note = 头部缓存行对齐（64 字节）。Bitmap 紧随其后。Payload 紧随 bitmap。所有偏移均由头部字段可算出 — 无需额外指针。

force-queue-sync-title = 同步模型
force-queue-sync-lead = 单生产者 / 单消费者无锁协议 — 无 CAS 循环，无互斥锁：
force-queue-sync-li-1 = Java 写 payload + 置位 bitmap bit，release 语序
force-queue-sync-li-2 = Java 推进 head，release 存储
force-queue-sync-li-3 = Rust 读 head，acquire 加载（与 Java release 配对）
force-queue-sync-li-4 = Rust 处理 [tail, head)，清除 bitmap bit，release 语序
force-queue-sync-li-5 = Rust 推进 tail，release 存储
force-queue-sync-li-6 = head 回绕时 generation 计数器解决 ABA，无需重量级原语

force-queue-stride-title = Stride 模式
force-queue-stride-desc = stride 字段控制的两种 payload 格式：
force-queue-stride-col-mode = 步长
force-queue-stride-col-desc = 布局
force-queue-stride-col-use = 适用场景
force-queue-stride-6-desc = body_id (f64) + force.x + force.y + force.z (6 f64 = 48 字节)
force-queue-stride-6-use = 纯力施加（最常用）
force-queue-stride-7-desc = body_id + force.x + force.y + force.z + torque.x + torque.y + torque.z (7 f64 = 56 字节)
force-queue-stride-7-use = 力 + 力矩合在一个槽位（如带力臂的推进器）

force-queue-ffi-title = C FFI 接口
force-queue-ffi-desc = rigid_body.h 暴露单一入口：

force-queue-jni-title = Java 生产者（JNI）
force-queue-jni-desc = Java 生产者用 DirectByteBuffer 封装队列内存，用 VarHandle 做 head / bitmap 的原子访问：

force-queue-ffm-title = Java 生产者（FFM / Java 25+）
force-queue-ffm-desc = FFM 生产者把同一块分配映射为 MemorySegment，用 VarHandle 走相同协议，无需 JNIEnv：

force-queue-test-title = 集成测试
force-queue-test-desc = mps-test/src/rapier/force_queue_integration.rs 覆盖完整循环：

force-queue-perf-title = 性能要点
force-queue-perf-li-1 = 每帧一次 rigid_body_consume_force_queue 调用 — 力热路径零 JNI
force-queue-perf-li-2 = 批量 N 个力 → 1 次 FFI 调用；将 FFI 开销分摊到成千上万个体
force-queue-perf-li-3 = 缓存行对齐头部 + bitmap；伪共享最小化
force-queue-perf-li-4 = Capacity 为 2 的幂 → 位掩码快速取模（无除法）

# ---- Natural Disasters ----
nav-disasters = 自然灾害
dis-tag = 物理域扩展
dis-title = 自然灾害模拟
dis-desc = 台风 / 龙卷风 / 冰雹三种灾害源挂接在 WorldHandle 上：Rankine 涡风场、冰雹冲击与气旋式压降，逐帧驱动全部动态刚体。
dis-model-title = 三种灾害模型
dis-model-lead = 纯场公式在 mps_formula::disasters（无 Rapier 状态），世界侧 disaster_* C ABI 把场转成力。
dis-model-typhoon-title = 台风 / 飓风（热带气旋）
dis-model-typhoon-desc = Rankine 型涡旋：最大风半径内线性增长、外侧 (Rm/r)^0.6 衰减；径向入流 + 风暴平移 + 边界层幂律高度剖面。spin = ±1 区分南北半球。
dis-model-tornado-title = 龙卷风
dis-model-tornado-desc = 垂直轴 Rankine 组合涡，核心上升气流按正弦剖面集中，漏斗顶以上线性衰减；气旋式压降 Δp = ½ρv² 可采样。
dis-model-hail-title = 冰雹
dis-model-hail-desc = 水平圆盘落区：二次阻力终端速度落下的冰雹对落区内动态刚体施加确定性捕获冲量，intensity 控制每 m² 每秒期望冲击数。
dis-model-note = 台风与飓风是同一模型的不同区域称呼 —— 西北太平洋叫台风，大西洋叫飓风，用 spin 符号区分半球。
dis-frame-title = 每帧调用顺序
dis-frame-lead = 灾害源是"场 → 力"管线：先推进风暴，再把场施加为力，最后物理 step。
dis-frame-note = disasterApplyForces 的 airDensity 传 0 取 ISA 海平面默认 1.225 kg/m³；两个计数器是"本次调用"语义。
dis-api-title = C ABI 一览
dis-api-note = 全部入口返回 u8 状态码（ERR_OK = 0），ffi_guard 包裹防 panic 跨界。Vec3 在 JNI 层拆成三个 double。
dis-java-title = Java 示例
dis-java-lead = mps-jni 在 RapierNative 上导出 disasterAddTyphoon / disasterApplyForces 等方法；out 参数为 Java 分配的 native 缓冲指针。
dis-java-note = out 缓冲用 ByteBuffer.allocateDirect 或 Unsafe.allocateMemory 分配，按 f64 原生字节序写入。
dis-det-title = 确定性回放
dis-det-lead = 冰雹冲击数与横向散布由 splitmix64 以（源 id + 刚体句柄）混种确定性生成。
dis-det-body = 同一世界状态 + 同一调用序列 = 逐位一致的结果，利于录像回放与测试。风场本身是纯函数采样，天然确定。

# ---- Volcano ----
nav-volcano = 火山喷发
vol-tag = 物理域扩展
vol-title = 火山喷发模拟
vol-desc = 喷发烟柱流场 + 火山弹弹射 + 热暴露：对烟柱内/喷口附近的刚体施加上升气流拖拽与冲击，并按温度渐进熔化（质量流失直至原地禁用）。
vol-model-title = 三个子模型
vol-model-lead = 纯场公式在 mps_formula::volcano；世界侧 volcano_* C ABI 持有火山源与逐刚体热/熔化状态。
vol-model-plume-title = 喷发烟柱
vol-model-plume-desc = 随高度线性展宽的高斯柱：核心上升气流在 1.2 倍柱高处衰减为零，柱顶蘑菇帽径向外流；温度按同剖面从熔岩温度降到环境温度。
vol-model-bomb-title = 火山弹
vol-model-bomb-desc = 近喷口区确定性弹射（splitmix64）：上抛为主 + 径向外偏 + 抖动的捕获冲量，以"总冲量/dt"的等效力走 add_force 管线。
vol-model-melt-title = 渐进熔化
vol-model-melt-desc = 牛顿热交换趋向暴露温度；超过熔点后按超热线性损失质量（set_additional_mass 逐步收缩）；剩 5% 时原地禁用并上报句柄。
vol-melt-title = 熔化管线
vol-melt-lead = 温度与质量缩放是显式欧拉逐帧积分，全部参数（熔点/熔化速率/交换率）按 apply 调用传入 —— 同一火山对不同材质给不同熔点。
vol-melt-note = massScale ≤ 5% 即视为完全熔化；末帧过冲可能使最终质量略低于阈值。熔化的刚体保持禁用，volcanoClear 会重置热状态但不会复活它。
vol-api-title = C ABI 一览
vol-api-note = lava_temperature 传 0 取玄武岩默认 1473.15 K；max_updraft 可为 0（熔岩湖：无风全热暴露）；ejecta_rate = 0 关闭火山弹。
vol-java-title = Java 示例
vol-java-lead = mps-jni 在 RapierNative 上导出 volcanoAdd / volcanoApply 等方法；逐体热状态以打包句柄为键存在世界里。
vol-java-note = volcanoBodyTemperature 适合做 UI 血条/冒烟特效；volcanoSetBodyTemperature 可脚本化预热（或点燃可燃物）。
vol-det-title = 延迟刷新的坑
vol-det-lead = 与灾害模块同源的实现注意：刚体质量属性在首次 step 前是延迟计算的。
vol-det-body = body.mass() 首帧报 0 → 质量基准惰性捕获；world_com 首帧是过期原点 → 采样用 translation()；apply_impulse 直改速度会丢首帧 → 冲量走 add_force 管线。volcano_apply 内部已全部处理，Java 侧无需关心。

# ---- Recipes (migrated from the README) ----
nav-recipes = 实战配方

recipes-tag = / 实战配方
recipes-title = 实战配方
recipes-desc = 照着当前头文件与 JNI 面写的可运行代码：最小闭环、arena 热循环、逐 body 变更检测，以及容易被绊住的实战清单。
recipes-min-title = 1. 最小闭环：一个球落到地面（Java / JNI）
recipes-min-lead = JNI 符号是 Java_org_polaris2023_mps_MPSNative_<方法名>，所以声明 native 方法的类必须正好叫 org.polaris2023.mps.MPSNative；包名写错只会在运行期变成 UnsatisfiedLinkError。
recipes-min-files = 声明和程序分两个文件：MPSNative.java 只放声明（包名、类名、public static native 块），MPSTest.java 放程序本体并静态导入这些声明；crates/mps-test/java/<scenario>/ 下的 JNI smoke fixture 都是这个形状。
recipes-min-error = world_step 返回 void：被拒的步进只能从错误槽看（abiLastErrorCode()）。错误槽是线程本地的，而且每个 cdylib 一份——同时装了 mps-jni 和 mps-ffm，就要向产生错误的那一个去读。
recipes-min-fixture = crates/mps-test/java/quickstart/ 是同一件事的无脚手架版本：建世界、铺地面、丢立方体、步进 60 次、读回 y、销毁并验证二次销毁被拒。不需要 Maven / Gradle，在仓库根目录执行（把 <mps.dll> 换成本机库的绝对路径）：
recipes-min-output = 输出（末位随构建模式与平台有微小差异，下面是 JDK 21 与 JDK 17 一致的结果）：
recipes-min-pose = 读位姿走 rigidBodyGetTranslation 会返回一个新的 double[3]；每帧都读姿态的宿主应改用 out 参数版 rigidBodyGetTranslationOut 或共享内存竞技场，省掉每次调用的分配。二次 worldDestroy 得到 ERR_INVALID_ARGUMENT (2)：JNI 层在进入 C 之前就拒绝已销毁句柄。
recipes-hot-title = 2. 热循环：共享内存竞技场（每帧只调一次 JNI）
recipes-hot-lead = 力的写入和状态读取都直接读写一块内存，world_step 是唯一一次 JNI 调用。命令协议是 v3：命令槽 64 字节（cmd_type@0、body_index@4、a0..a6@8..64），flags 的 16..32 位必须声明协议版本（MPS_CMD_PROTOCOL_VERSION = 3），否则整批命令被拒并记进拒绝计数。
recipes-hot-header = 所有偏移都从 header 读，不要按容量或旧版本推算：flags@12、cmd_write@44、body_slot_stride@48、cmd_slot_stride@56、cmd_ring_offset@96、cmd_rejected@124、body_slots@152、body_cold_slots@160、body_cold_slot_stride@168；mps-core 的 header 是 176 字节。
recipes-hot-slot = body 槽是 144 字节（布局版本 6）：+88 之后追加了朝向四元数 +96..+128，再追加 flags 字 +128（bit0 = 变更位）与 12 字节保留区。不常读的逐 body 字段（质量、阻尼、重力倍率、锁定轴、CCD/enabled）在独立的 cold 区，每条记录 64 字节，基址与步长由 header 的 160/168 公布。
recipes-hot-cmd = 常用命令号：0 AddForce、2 SetVelocity、3 SetPose（位置 + 单位四元数）、4 ApplyImpulse、6 WakeUp、12 AddForceAtPoint、15 ApplyImpulseAtPoint；两个 arena flavour 的命令编号与布局完全一致。
recipes-changed-title = 3. 逐 body 变更检测：载荷相对上一帧变了吗？
recipes-changed-lead = flags 的 bit0（BODY_SLOT_FLAG_CHANGED = 1）表示本帧发布的载荷是否与上一个已发布帧携带的载荷不同：任何载荷字节不同就置 1，逐字节完全相同就清 0。
recipes-changed-why = 它不额外占内存：arena 只有一块区域，槽里现有的字节就是上一帧发布出去的载荷。写者先把旧载荷读进一个小的栈上缓冲、与即将写入的载荷比较，再进 seqlock（generation 置为奇数）写入载荷与这一位。所以这一位与它描述的载荷永远在同一个 generation 窗口内发布。
recipes-changed-use = 语义必须说清，因为最自然的读法是错的：它的意思是"与我正在读的这一帧的前一帧不同"，既不是"动过"，也不是"变过"。渲染器、物理调试视图或 GPU 上传器可以跳过所有这一位为 0 的 body，因为手里已有的字节就是槽里的字节。
recipes-notes-title = 4. 实战清单（容易被这些绊住）
recipes-note-1 = world_step 没有返回值：被拒的步进只看错误槽。mps-core 要求 0 < dt ≤ 1 s，mps-cosmos 是 0 < dt ≤ 10 s；cosmosWorldStep 成功返回毫秒数（不是 0），步进被跳过或拆成子步时才是负数。
recipes-note-2 = cosmos 的中央天体假定在世界原点：大气阻力、太阳辐射压和后牛顿项都建立在这个前提上；太阳方向另外用 cosmos_world_set_sun_position 给。
recipes-note-3 = handle 不跨世界：句柄带活表校验，另一个世界铸造的句柄会被拒绝，而不是读到已释放内存；竞技场里用的是索引，不是句柄。
recipes-note-4 = 两套 id 别混：刚体/碰撞体用 handle（u64），角色体、载具、触发区、破碎体、软体、流体一律用密集 id（int）；把 handle 当 id 传只会得到 ERR_NOT_FOUND。
recipes-note-5 = shape_type 是整数编码：0 Ball(a = 半径)、1 Cuboid(a,b,c = 半长)、2 CapsuleY(a = 半高, b = 半径)、3/4 CapsuleX/Z、5 Cylinder、6 RoundCylinder、7 Cone、8 RoundCone、9 RoundCuboid（第四个参数是圆角）。
recipes-note-6 = 四元数：SetPose 里的全零四元数是"保持当前旋转"的哨兵；非单位四元数、非有限参数一律拒绝，不会被悄悄归一化。
recipes-note-7 = 事件环形缓冲要先 init：没调 worldInit*EventRing 就 drain，拿到的是 0 条，而且不是错误。
recipes-note-8 = 默认 features 不是空集：宿主库默认启用 arena，可选桥接功能和 profiler 仍默认关闭。anvilkit-bridge / relative-force 的符号不在默认库里，编译能过、加载才炸；verify 的 headers / headers-cc 两步就是为这个存在的。--no-default-features 不会删除已发布的 arena 入口，而是让调用明确返回 ERR_UNSUPPORTED。
recipes-note-9 = 生成物别手改：include/*.h、crates/mps-web/src/metrics.rs 都会在 verify 里被重新生成并比对。
recipes-note-10 = 存档要绝对路径，且读不出来的存档会被明确拒绝，而不是还原成一个看似正常的空世界。

# ---- 实战示例 ----
ex-s1-title = 分段映射
ex-s1-p1 = java.nio.ByteBuffer 用 int 做下标，所以单次映射永远不可能超过 2 GiB —— 这是 JDK 的性质，不是引擎的上限。需要更大的 arena 就是一个逻辑 arena 切成若干个 1 GiB 的段，宿主逐段映射。逻辑布局一点没动：header 偏移、槽位步长、命令协议全都保持不变；只要 arena 装得进一段，worldGetArenaDirectByteBuffer 拿到的仍然是整块。
ex-s1-p3 = 每个访问单元都完整地落在一段之内：切点只落在区域边界或该区域步长的整数倍上，因此 body 槽、命令槽、碰撞体槽、事件槽、handle 表项都不会被切成两半。worldGetArenaSegmentBodyBase / ..._BodyCapacity 直接把每段的 body 区间交给宿主，宿主不需要自己重算这套算术。header flags 的第 0 位（MPS_CORE_ARENA_FLAG_SEGMENTED）标记"需要多段映射"；MPS_CORE_ARENA_SEGMENT_BYTES（1 GiB）与 MPS_CORE_ARENA_MAX_SEGMENTS（1024）界定上限，各容量上限为 1e8 槽，MPS_CORE_MAX_ARENA_TOTAL_BYTES 也从 256 MiB 的硬顶变成 1 TiB 的总量。cosmos arena 完全对齐（cosmos_world_get_shared_arena_segment_* / cosmosWorldGetSharedArenaSegment*）。
ex-s2-title = 访问模式与 bundle
ex-s2-p1 = bundle 是两层，不是一句"编译期不做取舍"：
ex-s2-ol2-1 = 运行期协商与拒绝（原本只有这一层）：一次部署 = mps 加上（可选的）一到两个模式库，放在宿主库旁边，宿主在运行期去问它 —— 和 GPU 那套同构；
ex-s2-ol2-2 = 构建期裁剪：mps-core 的 arena feature（默认开启，所以现有构建一个字都不变）决定宿主库里有没有 arena 实现。--no-default-features 编出来的宿主没有发布器、命令环、分段机制和槽写入器，只剩那 15 个 world_*arena* 符号按文档拒绝。
ex-s2-p3 = 这不是"感觉小了"，是量出来的（本仓库、Windows、release + strip + thin LTO）：cargo build -p mps-jni --release = 9,242,624 字节，cargo build -p mps-jni --release --no-default-features = 9,191,936 字节，差 50,688 字节（约 0.55%）；dev profile 是 17,486,848 → 17,419,776，差 67,072 字节。省掉的不是整个 mps-arena：那个 crate 是两份 arena 共用的协议，mps-cosmos 有自己的 arena，所以它仍然在库里；走掉的是 mps-core 这一份实现（SharedPhysicsArena：命令 drain、body/collider/joint 槽写入、力报表、积分参数、分段规划）。
ex-s2-t4-h1 = 宿主旁边放了什么
ex-s2-t4-h2 = 宿主可以走哪条路
ex-s2-t4-r1c1 = 只有 mps
ex-s2-t4-r1c2 = 经典 FFI 回读：每个值一次 JNI 调用。完备，处处可用
ex-s2-t4-r2c1 = mps + mps-arena
ex-s2-t4-r2c2 = arena 模式：每个 world 映射一块缓冲区，整帧从缓冲里读
ex-s2-t4-r3c1 = mps（--no-default-features）+ mps-arena
ex-s2-t4-r3c2 = 仍然只有经典 FFI 回读：库在，宿主没编入 arena，于是明确拒绝并报 ERR_UNSUPPORTED，不会假装可用
ex-s2-t4-r4c1 = mps + mps-unsafe
ex-s2-t4-r4c2 = Unsafe 模式：同一块 arena，走 sun.misc.Unsafe（不需要 java.lang.foreign）
ex-s2-p5 = 到底是谁在写槽。 这个库已经不只是"描述符 + 拒绝"了：mps-arena 导出 mps_arena_publish_frame_v1，用一个回调表从主机接收一串普通记录，然后发布整帧——每个槽的 seqlock 窗口、变更位、body 计数和帧代数全由它写。库永远看不到 PhysicsWorld；世界所有权仍在主机，主机只负责把刚体转换成那些记录。正因如此，"把 publisher 从主机里裁掉、放进库里"才是一个打包选择而不是重写。这句话有两个边界：契约覆盖的是热 body 槽与 body 计数，不含 collider、joint、cold 记录、event ring、force report 和 handle 表——那些仍由主机自己发布；而且委托的一步会开两个发布窗口而不是一个（PUBLICATION_WINDOWS_PER_STEP），想同时读两类区域的读方必须跨两个窗口读。两条路径产出的 body 槽逐字节相同有测试钉住，所以这是事实而不是声明。
ex-s2-t6-h1 = mps + 两者
ex-s2-t6-h2 = 两种模式都可用；它们是叠加关系，不是二选一
ex-s2-p7 = 裁掉之后必须是明确的拒绝，不是假的成功。未编入 arena 的宿主库里：
ex-s2-t8-h1 = 调用
ex-s2-t8-h2 = 返回
ex-s2-t8-r1c1 = worldCreateSharedArena
ex-s2-t8-r1c2 = false，lastErrorCode() = ERR_UNSUPPORTED（5），两个 out 参数不动
ex-s2-t8-r2c1 = worldDestroySharedArena / worldResetSharedArenaEvents
ex-s2-t8-r2c2 = void，什么也不做，lastErrorCode() = ERR_UNSUPPORTED
ex-s2-t8-r3c1 = worldGetSharedArenaAddress / ...Size / ...SegmentAddress / ...SegmentSize / ...SegmentLogicalStart
ex-s2-t8-r3c2 = 0
ex-s2-t8-r4c1 = worldGetSharedArenaDropped / ...RejectedCommands / ...SegmentCount / ...SegmentBodyCapacity / ...SegmentHandleCapacity
ex-s2-t8-r4c2 = 0
ex-s2-t8-r5c1 = worldGetSharedArenaSegmentBodyBase / ...HandleBase
ex-s2-t8-r5c2 = 0（不是 u32::MAX，那个值留给"这一段没有 body 槽"）
ex-s2-p9 = "地址为 0 + 段数为 0"依旧是宿主要处理的普通情况（还没建 arena 的宿主就是这样），所以区分"没建 arena"和"根本没编入 arena"的是 lastErrorCode() 与 worldCreateSharedArena 的返回值。想提前问也可以：FFM 探测库里的 abi_supports_arena() 直接回答这个构建事实（默认构建返回 1，裁剪构建返回 0）。
ex-s2-p10 = 同一件事把模式探测也改对了：可用 = 编入了 且 库在场。以前"库在场"就等于"模式可用"，于是"裁剪过的宿主 + 旁边放着 mps_arena.dll"会宣传一个它服务不了的模式。现在这种组合下 modesEnabled() 不会置那一位、modeAvailable() 返回 false；报告里每个模式多一个 compiled 字段，并给出与"没找到库"不同的 RESOLUTION_NOT_COMPILED（7）——"文件在，但这个宿主不是按它编的"。宿主甚至不去 dlopen 那个文件：它已经知道答案，没必要为此跑别人的初始化代码。
ex-s2-p12 = 探测顺序：先在宿主库自己所在的目录里找 mps-arena.dll / mps_arena.dll（mps-unsafe 同理），也就是说 Windows 上用 GetModuleHandleExW、unix 上用 dladdr —— 不是 current_exe()，那拿到的是 JVM 自己；然后在 MPS_MODE_PATH 列出的目录里按顺序找；到此为止。它绝不会把裸文件名交给加载器：裸名会走操作系统的搜索路径，可能把宿主和另一个版本的引擎配到一起。只有在导出了该模式自己的描述符符号（arena 是 mps_arena_mode_descriptor_v1，unsafe 是 mps_unsafe_mode_descriptor_v1，两个名字不同所以两个库可以链进同一个二进制）、并且该描述符通过了版本/模式/名称检查（mps-mode-abi）时，库才会被接受；其余情况一律拒绝并报告，不猜。找不到文件不是错误：那意味着这次部署走经典路径，lastErrorCode() 不会被动过。
ex-s2-p13 = 加载是纯增量：描述符里的契约版本就是宿主在信任其后的符号之前要比对的东西；宿主会把库一直保持加载到进程结束，所以它交出去的指针永远不会比代码活得久。线格式、状态码和 bundle 模型本身写在 mps-mode-abi 的文档里。
ex-s3-title = 卫星绕地球一圈
ex-s3-p2 = 步进返回码有语义，而且成功不是 0：正数 = 这一步实际推进的毫秒数（dt = 1 s → 1000，dt = 10 s → 10000），-1 = 被拆成多个子步，-2 = dt 非有限，-3 = dt ≤ 0，-4 = dt 超过 10 s 硬上限，i32::MIN 是 panic 兜底哨兵（此时错误槽已经写了 ERR_INTERNAL）。所以判失败要写 r < 0，不要写 r != 0。
ex-s4-title = Rust 侧离线计算
ex-s4-p1 = 公式层没有世界、没有 Rapier、没有 handle，可以当纯数值库用；非法输入返回 None / Err，不会悄悄给一个 NaN。
ex-s4-p3 = 同一批公式还有 163 个 extern "C" 入口，JVM 可以只装 mps-ffm 用 FFM 直接调，不经过世界 API；那几个入口的错误就从 mps-ffm 的错误槽读。
ex-s5-title = 先开关，再建体
ex-s5-p2 = 一旦某一步的权威数据超过预算，这一步会关掉管线并计数跳过——单步成本由配置封顶，而不是由场景决定。软体与粒子管线现在都有完整的 JNI 面（softPipeline*、fluid* / particlePipeline*），下面的实战项目就是用它做的。
ex-s6-title = 射线查询与排除自身
ex-s6-p1 = RayHit 是 48 字节的 repr(C)：collider@0（u64）、time_of_impact@8（f64）、normal@16（3×f64）、feature@40（u32）。滤波器里最常用的是"排除自己所在的刚体"，否则射线第一下就打在自己身上。
ex-s6-p3 = flags 是 rapier 的 QueryFilterFlags 位集（排固定体 / 运动学 / 动态体 / 传感器等），memberships/filter 是碰撞组，use_groups 关掉时两者被忽略。同一套滤波参数在 queryCastRay、queryCastShape、queryProjectPoint、queryIntersect* 上通用。
ex-s7-title = 第三人称角色控制
ex-s7-p1 = 角色体是第三种体类型，用密集 id 而不是 handle：characterBodyCreate 返回的 long 就是那个 id，后面所有调用都按 int id 传。
ex-s7-p3 = characterBodyMove 的返回值就是"当前是否接地"，出参里带本次实际位移和是否正在沿坡下滑。角色移动不走 solver：需要推动别的刚体时，再调 characterBodySolveImpulses(world, cid, dt, characterMass)。
ex-s8-title = 射线载具
ex-s8-p2 = vehicleControllerUpdate 只负责把力注入世界，真正的积分还是 worldStep。这套车是射线车：轮子靠向下打射线找地面，所以需要真实重力（不能 gravity_scale = 0）和真实地形碰撞体，空中会走静态载荷回退。
ex-s9-title = 一次性触发事件
ex-s9-p2 = 边沿模式 + consume 是唯一可靠的一次性用法：不消费的话同一次进入会在后续 poll 里继续可见。
ex-s10-title = Voronoi 破碎
ex-s10-p2 = 触发模式：0 手动（fractureMeshBodyTrigger）、1 应力强度、2 Griffith 能量判据、3 疲劳（累计损伤到 1.0）。自动崩解会读接触力队列 —— 单消费者语义，读完即清空。
ex-s11-title = 体素地形
ex-s11-p2 = byte[] 会按 size_x * size_y * size_z 做长度校验：短数组直接拒绝（ERR_INVALID_ARGUMENT），不会被越界走。软体要挖块用 softBodyVoxelDig，粒子和地形的联动用 softGranularLinkVoxelDig。
ex-s12-title = 碰撞与接触力事件
ex-s12-p2 = CollisionEventRecord 32 字节：started@0(u8)、collider1@8、collider2@16、sensor@24、removed@25。接触力事件是 80 字节一条，除了两个碰撞体还带合力、合力大小、最大力方向和最大力大小——做"砸坏了没有"这类判定就用它。门槛可以先在 colliderBuilderSetContactForceEventThreshold 里设好，别把每一帧的接触都灌到 Java 里。
ex-s13-title = 录帧、导出与回放
ex-s13-p2 = cosmos_world_save / cosmos_world_load 是另一条路，而且语义是"成为那个世界"，不是合并：读档会清掉现有的帧图、体和引力源，句柄不会和旧世界混在一起。mps-core 这一侧只有内存快照（world_body_snapshot / world_dynamic_body_snapshot）加录帧回放，文件归档在 mps-cosmos。录帧适合做确定性复现，归档适合做关卡和任务存档。

# ---- 八个太阳系模拟 ----
sol-s1-p1 = 七个用 mps-cosmos 做的教学示范：示范一八颗行星放进日心系跑一天，示范二地月系统 + Hill 球，示范三/四双星与三体恒星系统各带一次弹弓，示范五用一条 112 字节的描述派生整条小行星带，示范六是"一次穿越、两次助推"的连环弹弓，示范七是 N 颗恒星成环的预演，示范八是"后羿射日"：十个太阳、九支箭、一颗行星重新演化。前七个只用到同一小组调用：设中央天体 → 注册引力源/登记 n 体质量 → 插入天体 → 每 10 s 推一步 → 读回位置与速度。
sol-s1-p2 = 两个示范共用的 native 声明（类名必须正好是 org.polaris2023.mps.MPSNative）：
sol-s2-title = 示范一：日心系八行星，一天一帧
sol-s2-p1 = 要教的四件事：
sol-s2-ol2-1 = 中央天体放原点：cosmosWorldSetCentralBody(world, 0) 把太阳放在原点，cosmosWorldAddCelestial(world, 0, 0) 注册太阳引力场（球谐 0 阶 = 只取 GM）。行星就绕着原点转，坐标不会因为日心距离大而损失精度。
sol-s2-ol2-2 = 用近日点初始条件插入：给定半长轴 a 和偏心率 e，近日点距离 r_p = a(1-e)，近日点速度由 vis-viva 给出 v_p = sqrt(GM(1+e)/r_p)。这是最省事的"把真实轨道数据变成初值"的办法。
sol-s2-ol2-3 = 一步最多 10 s：dt 硬上限 10 s，所以"一天"就是 8640 次调用。想省 Java 侧循环可以用 cosmosWorldStepN(world, 10.0, 8640)，但注意它的返回约定不同：0 = 成功，1/2/3 = 非有限 / ≤0 / 超上限。
sol-s2-ol2-4 = 成功返回毫秒数：cosmosWorldStep 成功返回 10000（10 s），不是 0；只有 < 0 才是被跳过。
sol-s2-p4 = 对照理论值：一天转过 v·t/r，水星 ≈ 4.1°、金星 ≈ 1.6°、地球 ≈ 1.0°、海王星 ≈ 0.006°。打印出来的经度就是仿真值，差多少就是这一天的数值误差——这正是下一步做对比实验的入口。
sol-s2-p5 = 把它变成实验：把 cosmosWorldCreate 的第 4 个参数从 2（Yoshida4）换成 0（RapierForce，一阶半隐式）或 4（ForestRuth8），再跑一天比较经度误差；或者把第 5 个参数（verlet_substeps）从 1 调到 8，看误差怎么降。
sol-s3-title = 示范二：地月系统 + Hill 球
sol-s3-p1 = 要教的四件事：
sol-s3-ol2-1 = 换中央天体：cosmosWorldSetCentralBody(world, 3) 把地球放在原点；cosmosWorldAddCelestial(world, 3, 4) 打开地球的球谐 4 阶场（J2 项就来自这里）。
sol-s3-ol2-2 = 多体引力源：cosmosWorldAddMoon(world, 0) 把月球也登记成引力源，索引是内置卫星表里的位置（0 = 月球），越界返回 -1 而不是被夹到表尾。
sol-s3-ol2-3 = Hill 球：cosmosHillRadiusFor(world, body, a, e) 算 r_H = a(1-e)·(m/3M)^(1/3)，告诉你"这颗卫星能稳住多远"。没设中央天体、或者给了不存在的天体句柄时返回 NaN；偏心率会被夹到 0..=1。
sol-s3-ol2-4 = 同一天，量级差很远的两个轨道：月球（3.844e8 m）一天走 13.2°，GEO 卫星（4.2164e7 m）一天走一圈多。
sol-s3-p4 = 对照理论值：月球相位一天 ≈ 13.2°（360°/27.3 d）；月球 Hill 球 ≈ 5.8e7 m（约轨道半径的六分之一，所以月球很稳）；而一颗 1 t 的 GEO 卫星 Hill 球只有 ~1.6 m——卫星靠的是测控，不是自身引力。地球绕太阳的 Hill 球则是熟知的 ≈1.5e9 m。
sol-s3-p5 = 把它变成实验：把月球换成火星的 Phobos（a = 9.376e6 m、v = 2138 m/s、m = 1.06e16 kg）再算 Hill 球，看它为什么正在往火星上掉；或者把 cosmosWorldAddMoon(world, 0) 换成 (world, 1)（其他卫星）对比引力源索引。
sol-s4-title = 示范三：双星系统（circumbinary 行星 + 弹弓效应）
sol-s4-p1 = 要教的五件事：
sol-s4-ol2-1 = 不需要新 API 就能跑多恒星：把每颗恒星当普通动态天体插入，再对每颗调一次 cosmosWorldAddNBody(world, body, mass)，世界就会在所有动态天体之间做牛顿两两吸引。cosmosWorldCreate 的最后一个参数是软化长度的平方（这里 (5e9)²），避免近距离接触时出现奇点。
sol-s4-ol2-2 = 双星轨道：等质量 1 M☉、间距 d = 0.2 AU、圆轨道。两颗各绕共同质心 d/2，速度 v = sqrt(G·M/(2d)) = 47.1 km/s，周期 ≈ 23 天。
sol-s4-ol2-3 = P 型（circumbinary）行星：放在 1 AU，也就是 5 倍双星间距之外（稳定区通常要 ≥ 2.5–3 倍），速度按"一颗 2 M☉ 恒星"算：v = sqrt(2GM/r) = 42.1 km/s。
sol-s4-ol2-4 = 弹弓要瞄准恒星的将来位置：恒星在动，直着瞄当前位置只会打空。圆轨道上 θ = v·t/r，瞄 t 之后的落点，再加一个瞄准偏置（impact parameter）——偏置就是弹弓的"擦过距离"。
sol-s4-ol2-5 = 能量从哪来：探测器 1000 kg，恒星 2e30 kg，差 27 个数量级，所以恒星几乎不变速，探测器却拿到了恒星轨道运动的一部分能量（实测 +27%）。
sol-s4-p4 = 实测（也是仓库里那条测试的断言）：探测器从 214 km/s 提到 271 km/s（+27%），双星间距保持在 0.2 AU ± 0.8%，circumbinary 行星的轨道半径漂移 < 5%，四体总动量守恒到 1e-6 以内。
sol-s4-p5 = 把它变成实验：把瞄准偏置从 4e9 分别改成 1e9 / 1e10，看偏置越小增益越大、但姿态越难；把 cosmosWorldCreate 的最后一个参数（软化）从 (5e9)² 降到 (1e9)²，看近距离掠过的精度变化；或者给探测器加一个初速反向的兄弟，验证"迎着恒星来会减速、跟着恒星走会加速"。
sol-s5-title = 示范四：三体恒星系统（层级三体 + 弹弓）
sol-s5-p1 = 要教的四件事：
sol-s5-ol2-1 = 层级三体怎么摆：内双星（0.2 AU）+ 外层第三颗星（5 AU）。外层不是"绕内双星转"，而是整个系统绕总质心转：v_rel = sqrt(G·3M/d_out)，AB 对分到 d_out/3（质量 2M 的那一边），C 分到 2·d_out/3。这样初始总动量为零，系统不会整体漂走。
sol-s5-ol2-2 = 三颗都要登记：cosmosWorldAddNBody 三发；少一颗，那颗就不参与两两吸引。
sol-s5-ol2-3 = 弹弓第二次用：外层星速度只有 ~15 km/s，t 之后几乎没动，瞄它的位置 + 偏置即可，射线一样的直线瞄准就够用。
sol-s5-ol2-4 = 为什么层级能稳：内外周期比远大于 1（这里约 90:1），所以内双星在外星潮汐下能被当成"一个 2 M☉ 点"——这正是 P 型行星能存在的理由。
sol-s5-p4 = 实测：内双星间距与 AB–C 距离都在 5% 内保持，探测器速度在一次掠过之后变化超过 3%。
sol-s5-p5 = 把它变成实验：把外层从 5 AU 缩到 1.5 AU，看层级还稳不稳（内外周期比降到 ~10:1，内双星开始被撕）;让探测器先掠外层星、再掠内双星，做连环弹弓（经典"引力弹弓接力"）;或者把三颗星质量改成 2:1:0.5，看质心怎么偏。
sol-s6-title = 示范五：小行星带（一颗描述，按需派生十万颗岩石）
sol-s6-p1 = 要教的四件事：
sol-s6-ol2-1 = 带不是天体列表，是"轨道族 + 种子"：CosmosBeltSpec 只有 112 字节（半长轴区间、偏心率区间、倾角区间、真近点角区间、半径区间、名义数量、种子），cosmosBeltParticle(spec, index, out) 按索引确定性派生一颗。十万颗岩石只占一份描述，不占十万个刚体。
sol-s6-ol2-2 = 同一个 index 永远是同一颗：所以存档只要存这份描述，回放时 index 对得上；换 seed 就是另一条带。
sol-s6-ol2-3 = 近场是采样，不是枚举：cosmosBeltParticlesNear(spec, frame, x, y, z, radius, budget, out, capacity, outWritten) 的代价是 budget，不是人口；命中数超过 capacity 会返回 COSMOS_SPEC_TRUNCATED 并把 written 填满——不会静默丢。
sol-s6-ol2-4 = 先用 cosmosBeltValidate 验一遍：e_max ≥ 1、半长轴区间反了这类描述会在派生之前就被拒。
sol-s6-p4 = 实测（仓库里的三条测试）：同一个 index 两次派生逐位相同、换 seed 就变；200 个样本全部落在 [a_min(1-e_max), a_max(1+e_max)] 环带内且半径在声明区间；capacity = 16 + 大半径查询返回截断并把 16 个槽填满；e_max = 1.5 与倒置的半长轴区间都被 cosmosBeltValidate 拒绝。
sol-s6-p5 = 把它变成实验：把 seed 从 42 换成 43，看同一批 index 整条带错位；把 radius_max 拉高到 1e6，观察"大石头"分布（这正是按尺寸筛选渲染的依据）；把 count 从十万改成一百万，验证派生成本不变（count 只影响采样的加权，不参与迭代）。
sol-s7-title = 示范六：连环弹弓（一次穿越，两次助推）
sol-s7-p1 = 要教的五件事：
sol-s7-ol2-1 = 把系统做紧凑：内双星 0.05 AU、外层星 0.3 AU。层级还算成立，但一次穿越只要几天——10 s 的步长上限才跑得动。
sol-s7-ol2-2 = 连环不是"算两次瞄准"，而是一次瞄准 + 第一次偏折把轨道送进第二个靶区：从外层星外侧沿 −x 直着打进来，但在 y 方向留 8e9 m 偏置；引力把它朝内侧掰，于是它自然指向内双星。
sol-s7-ol2-3 = 实测：外层星最近 0.82e9 m，掠过时速度 200 → 385 km/s；随后进入内双星 10e9 m 以内，最终 290 km/s（+45%）。
sol-s7-ol2-4 = 第二次可能加也可能减：助推方向取决于内双星此刻的相位与掠过的几何。"连环"给的是两次相遇的机会，不是两次都送能量——把偏置改到 12e9 / 14e9，第二次就变成 20e9 m 开外，净效果掉到 +2% / −13%。
sol-s7-ol2-5 = 判失败看 r < 0：cosmosWorldStep 成功返回的是毫秒数。
sol-s7-p4 = 测试里的断言就是上面三条：外层星掠近距离 < 2e9 m、随后到内双星质心 < 1.5e10 m、第一跳速度 > 1.5 倍初速、终速相对初速变化 > 20%。
sol-s7-p5 = 把它变成实验：偏置 8e9 → 12e9 / 14e9，看第二次相遇距离怎么退到 20e9+、净增益怎么翻负；把内双星间距从 0.05 AU 改成 0.02 AU，看第二次助推变强还是变弱；或者把外层星换成 0.5 M☉，验证"轻的第一跳更少、但后续更容易被内双星捕获"。
sol-s8-title = 示范七：N 颗恒星的预演（把"能不能成环"交给模拟）
sol-s8-p1 = 要教的五件事：
sol-s8-ol2-1 = 环速度必须用真实的环上合力：v = sqrt(G·m/(4R) · Σ_(k=1..N-1) csc(πk/N))。用"包住质量"近似（sqrt(G·N·M/2R)）会得到错误初速——实测那样三元环抖得比五元环还厉害，那是速度给错了，不是物理。
sol-s8-ol2-2 = 预演 = 跑若干个穿越时间 + 记录最大半径偏差，穿越时间 t_cross = sqrt(R³/(G·N·M))。
sol-s8-ol2-3 = 实测（R = 0.02 AU、6 个穿越时间）：N=2 → 1.6%，N=3 → 2.6%，N=4 → 3.7%，N=5 → 4.9%——单调增长，二元最稳。
sol-s8-ol2-4 = N ≥ 4 的环在更长时间尺度上不稳定（Maxwell 判据）：跑 8 个穿越时间偏差会继续翻倍，跑到几十个就会散开。这就是预演的价值：别猜，跑一遍看偏差曲线。
sol-s8-ol2-5 = 同一组参数必须复现：seed 不参与这里（没有随机），同一初值跑两次偏差逐位相同——所以它可以进回归测试。
sol-s8-p4 = 把它变成实验：把 N 一路加到 7、10，看偏差怎么抬；把 R 拉大一倍（穿越时间变长、软化相对变小）看同样的 N 会不会更稳；给每颗星 10% 的质量扰动，验证"对称一破，环立刻塌"（这时偏差曲线会指数抬头，而不是慢慢涨）。
sol-s9-title = 示范八：后羿射日（十个太阳、九支箭、一颗行星重新演化）
sol-s9-p1 = 这是把前面所有零件拼起来的一课，也是唯一一课"物理和神话有分歧"的示范。
sol-s9-p2 = 神话：十日并出，焦禾稼，杀草木；后羿射落九日，留一日，天下安宁。 物理：行星的速度是按十个太阳的总质量匹配的。射掉九个之后，引力场瞬间只剩 1/10，而行星的速度没变——它不再被束缚，会直接飞走。所以"天下安宁"这件事，物理上必须有第二种作用把多余动能拿走（尘埃盘阻力、或者后羿再补一箭）。
sol-s9-p3 = 要教的六件事：
sol-s9-ol4-1 = 十日怎么摆：一颗太阳在质心原点，另外九颗在 0.05 AU 的环上。环速度不能拍脑袋，要用"中心星的引力 + 环邻星的合力"： v = sqrt(G·M/R + G·m/(4R) · Σ_(k=1..8) csc(πk/9)) ≈ 277 km/s。
sol-s9-ol4-2 = 行星相对推演：行星放在 0.3 AU，按十颗太阳的总质量给圆速度 v = sqrt(G·10M/r) = 172 km/s，周期 2πr/v ≈ 19 天。
sol-s9-ol4-3 = 射日在示范里是一次世界重建：cosmos_world_remove_body 自 ABI v5 起已存在，但九支箭的写法仍是：读出行星状态、销毁旧世界、用一颗太阳重建世界、把状态原样搬过去。状态连续、世界不连续，恰好就是神话里的那个断点。
sol-s9-ol4-4 = 射完之后行星立刻不服从：同一位置、同一速度，逃逸速度只有 sqrt(2GM/r) = 77 km/s，而它带着 172 km/s——超逃逸 2.24 倍。跑 5e4 s，半径从 4.488e10 m 涨到 4.557e10 m。
sol-s9-ol4-5 = 行星重新演化：把速度按比例降到新圆轨道速度 sqrt(GM/r) = 54 km/s（速度降到 31%，约 90% 的动能被拿走，这就是尘埃盘或第二支箭），同一半径上重新跑：半径只漂 1%，周期 2πr/v = 61 天——正好是原来的 √10 倍（19 × √10 ≈ 60）。
sol-s9-ol4-6 = 温度也一起算：辐照 ∝ 太阳数 / r²。十日时 10 单位，一日时 1 单位，同一半径上直接暗 10 倍——这就是"天下安宁"的量化版。
sol-s9-p6 = readState(world, body) 就是 cosmosBodyTranslationOut + cosmosBodyLinvelOut 各读一次、拼成 6 个 double——两个示范都用同一个写法。
sol-s9-p7 = 仓库里的测试把上面三段的数字都钉住了：相一半径漂 0.14%、相二速度是逃逸速度的 2.24 倍且半径在涨、相三半径漂 1% 内且周期落在 0.3 AU 的开普勒值上。
sol-s9-h4-8 = 延伸一：N 个太阳的 √N 定律（同一半径，只改太阳数）
sol-s9-p9 = 把太阳数当参数，行星放同一个半径 0.5 AU，圆速度必须按 v = sqrt(G·N·M/r) 走，周期按 1/√N 走。仓库里的测试对 N = 1 / 3 / 10 各跑一段，速度与公式符合到 2%、半径漂移 < 5%，周期比值也落在解析值上：
sol-s9-t10-h1 = 太阳数 N
sol-s9-t10-h2 = 0.5 AU 处需要的圆速度
sol-s9-t10-h3 = 周期
sol-s9-t10-r1c1 = 1
sol-s9-t10-r1c2 = 42.1 km/s
sol-s9-t10-r1c3 = 129 天
sol-s9-t10-r2c1 = 3
sol-s9-t10-r2c2 = 73.0 km/s
sol-s9-t10-r2c3 = 74.5 天
sol-s9-t10-r3c1 = 10
sol-s9-t10-r3c2 = 133.2 km/s
sol-s9-t10-r3c3 = 40.8 天
sol-s9-p11 = 也就是说：多一个太阳不是"快一点"，而是"快 √N 倍、周期短 1/√N"。这也是为什么十日当空时那颗行星只要 19 天就绕一圈（对比一日时的 61 天，比值正是 √10）。
sol-s9-h4-12 = 延伸二：只射掉一部分太阳，行星会留在一条椭圆上
sol-s9-p13 = 射日之后行星还束不束缚，只取决于一个比值：它的速度 ÷ 剩下 k 个太阳在该半径处的逃逸速度 = √(5/k)（因为原速度对应 10 个太阳的圆轨道，而逃逸速度对应 2k 个太阳）。
sol-s9-t14-h1 = 留下的太阳数 k
sol-s9-t14-h2 = v / v_esc = √(5/k)
sol-s9-t14-h3 = 结果
sol-s9-t14-r1c1 = 10（一箭未发）
sol-s9-t14-r1c2 = 0.71
sol-s9-t14-r1c3 = 圆轨道：0.3 AU，19 天
sol-s9-t14-r2c1 = 6（射掉 4）
sol-s9-t14-r2c2 = 0.91
sol-s9-t14-r2c3 = 束缚椭圆：a ≈ 0.90 AU、e ≈ 0.67，近日点 0.3 AU、远日点 1.5 AU、周期 ≈ 127 天
sol-s9-t14-r3c1 = 5（射掉 5）
sol-s9-t14-r3c2 = 1.00
sol-s9-t14-r3c3 = 恰好抛物线——临界，多射一个就留不住
sol-s9-t14-r4c1 = 1（射掉 9）
sol-s9-t14-r4c2 = 2.24
sol-s9-t14-r4c3 = 双曲逃逸（示范八主线的那个情形）
sol-s9-p15 = 测试里对 k = 6 的那条椭圆做了三项断言：比动能 < 0（束缚）、半长轴由 vis-viva 解出且 a > r、偏心率落在 0.5..0.85，并且再跑一段确认半径在往远日点涨。所以"后羿该射几个"在物理上是有答案的：射到 5 个是临界，射到 6 个以上行星才有家。
sol-s9-p16 = 把它变成实验：把 N_SUNS 从 10 改成 100，看行星需要的速度是不是真按 √100 = 10 倍走；或者只射掉 4 个太阳，然后让行星跑满 127 天，验证它回到近日点时半径正好是 0.3 AU（这条完整椭圆跑满要约 1.1e7 s，10 s 步长下是一百万步，用 --release 更好受）。
sol-tag = / 实战教学
sol-title = 八个太阳系模拟
sol-desc = 八个用 mps-cosmos 做的教学示范：日心系、地月、双星、三体、小行星带、连环弹弓、N 星成环与后羿射日。

# ---- 三级火箭入轨 ----
rkt-s1-p1 = 这是唯一一个实战测试而不是教学示范：一枚土星五号量级的三级火箭从赤道起飞，按固定俯仰程序飞，两次分离，868 s 后必须稳稳待在 200 km 轨道上。全过程由真引擎积分 —— 地球带谐项、US Standard Atmosphere 1976 大气、共享内存命令环都是 mps-cosmos 自己算的 —— 下面每个数字都由 crates/mps-test/src/cosmos/rocket.rs 每次运行断言，JNI 面由 crates/mps-test/src/jni/jni_rocket.rs 镜像验证。
rkt-s2-title = 车体（真实量级，土星五号级）
rkt-s2-t1-h1 = 级
rkt-s2-t1-h2 = 干重
rkt-s2-t1-h3 = 推进剂
rkt-s2-t1-h4 = 推力
rkt-s2-t1-h5 = 比冲
rkt-s2-t1-h6 = 质量流率
rkt-s2-t1-h7 = 满燃烧
rkt-s2-t1-h8 = 理想 Δv
rkt-s2-t1-r1c1 = 1（S-IC 类）
rkt-s2-t1-r1c2 = 130 000 kg
rkt-s2-t1-r1c3 = 2 150 000 kg
rkt-s2-t1-r1c4 = 34.5 MN
rkt-s2-t1-r1c5 = 263 s
rkt-s2-t1-r1c6 = 13 376.505 kg/s
rkt-s2-t1-r1c7 = 160.730 s
rkt-s2-t1-r1c8 = 3 281.195 m/s
rkt-s2-t1-r2c1 = 2（S-II 类）
rkt-s2-t1-r2c2 = 40 000 kg
rkt-s2-t1-r2c3 = 450 000 kg
rkt-s2-t1-r2c4 = 5.0 MN
rkt-s2-t1-r2c5 = 421 s
rkt-s2-t1-r2c6 = 1 211.064 kg/s
rkt-s2-t1-r2c7 = 371.574 s
rkt-s2-t1-r2c8 = 4 177.955 m/s
rkt-s2-t1-r3c1 = 3（S-IVB 类）
rkt-s2-t1-r3c2 = 12 000 kg
rkt-s2-t1-r3c3 = 105 000 kg
rkt-s2-t1-r3c4 = 1.0 MN
rkt-s2-t1-r3c5 = 421 s
rkt-s2-t1-r3c6 = 242.213 kg/s
rkt-s2-t1-r3c7 = 433.503 s
rkt-s2-t1-r3c8 = 2 730.650 m/s
rkt-s2-t1-r4c1 = 载荷
rkt-s2-t1-r4c2 = 100 000 kg
rkt-s2-t1-r4c3 = —
rkt-s2-t1-r4c4 = —
rkt-s2-t1-r4c5 = —
rkt-s2-t1-r4c6 = —
rkt-s2-t1-r4c7 = —
rkt-s2-t1-r4c8 = —
rkt-s2-p2 = 起飞质量 2 987 000 kg，一级推重比 1.1778，总理想 Δv 10 189.800 m/s。每次点火时的 堆叠质量 = 该级本身 + 它上面的一切，三级齐奥尔科夫斯基项就是这样加起来的。
rkt-s3-title = 三条 ABI 事实决定了这个模型的形状
rkt-s3-ol1-1 = 质量只能建体时设定。rigid_body_builder_set_additional_mass 是唯一写入点，所以刚体在燃烧中不可能变轻。取巧的办法不是假装：级内保持点火质量 m0，把推力按 m0/m(t) 缩放，于是刚体真正感受到的加速度是 T/m(t) —— 正好是变质量解。唯一没被修正的是阻力（引擎按常数 m0 除），一级关机时最多低估 3.6 倍（837/2987 = 0.28），折合账本上约 55 m/s 的不确定性，落在容差内，但写明而不藏。
rkt-s3-ol1-2 = cosmos_world_remove_body 自 ABI v5 起已存在，但本示范的分离仍然是一次世界重建：读状态、销毁世界、建下一级的世界、把状态搬过去 —— 和后羿那一课是同一招。三级就是三个世界，第三个留着滑行。
rkt-s3-ol1-3 = cosmos 侧也没有加力的 C 入口。推力走共享内存 arena（CommandType 0 = AddForce），每步一条命令，于是主循环看起来就是 arena 那个例子：写力、提交、步进、读回。
rkt-s4-title = 程序
rkt-s4-p2 = 完整程序（建世界、arena 头偏移 44/56/96/124、姿态 seqlock、两次分离、三级闭环关机）在 crates/mps-test/src/cosmos/rocket.rs；Java 侧是同一串调用， crates/mps-test/src/jni/jni_rocket.rs 证明 JNI 面这条通路确实通。
rkt-s5-title = 跑一次的结果
rkt-s5-t1-h1 = 阶段
rkt-s5-t1-h2 = 燃烧
rkt-s5-t1-h3 = delivered Δv
rkt-s5-t1-h4 = 重力损失
rkt-s5-t1-h5 = 阻力损失
rkt-s5-t1-h6 = 关机高度
rkt-s5-t1-r1c1 = 一级
rkt-s5-t1-r1c2 = 160.730 s（322 步）
rkt-s5-t1-r1c3 = 3 281.189 m/s
rkt-s5-t1-r1c4 = 496.198 m/s
rkt-s5-t1-r1c5 = 15.159 m/s
rkt-s5-t1-r1c6 = 59.957 km
rkt-s5-t1-r2c1 = 二级
rkt-s5-t1-r2c2 = 371.574 s（744 步）
rkt-s5-t1-r2c3 = 4 177.955 m/s
rkt-s5-t1-r2c4 = 409.491 m/s
rkt-s5-t1-r2c5 = 0.166 m/s
rkt-s5-t1-r2c6 = 189.280 km
rkt-s5-t1-r3c1 = 三级
rkt-s5-t1-r3c2 = 332.000 s / 可用 433.503 s（664 步）
rkt-s5-t1-r3c3 = 1 911.326 m/s
rkt-s5-t1-r3c4 = 0.205 m/s
rkt-s5-t1-r3c5 = 0.0002 m/s
rkt-s5-t1-r3c6 = 187.953 km
rkt-s5-p2 = 关机时刻 t = 864.304 s：高度 187.953 km、速度 7 795.516 m/s，当地圆速度 7 791.400 m/s （+0.053 %）。密切轨道 186.425 × 203.372 km，e = 0.001289，a = 6 573.035 km， 并且真的能飞完一整圈：5 303.467 s、10 607 步，比角动量相对漂移 4.397e-7， 比能量 -3.0320915e7 J/kg（为负 —— 束缚）。
rkt-s5-p3 = Δv 账本才是这个测试的重点：
rkt-s5-p5 = 断言的是 ideal >= delivered >= required，以及那个残差：1 130.353 m/s 的转向缺口就是这张俯仰表的代价 —— 说真实火箭的余量花在转向而不是花在凑数字上，这才是诚实的说法。
rkt-s6-title = 太空天气是一个开关，而且默认关着
rkt-s6-p1 = 大气默认是静态的：静日和太阳活动峰年的密度一样。cosmosWorldSetSpaceWeather(world, f107, f107Ref, alpha) 打开 F10.7 代理模型（密度 *= exp(alpha × (f10.7 − f10.7Ref))；只要纯函数的宿主可以直接用 space_solar_activity_density_correction）。取 alpha = 0.018 /sfu 时，70 → 200 sfu 会把密度乘上 10.38 —— 也就是 400 km 卫星的衰减会差一个量级，而同一个开关对 50 km 的阻力加速度用同样的倍数。两条诚实的限度：单一 alpha 与高度无关（真实热层在 400 km 的响应远大于 120 km）；并且这个设置是场景参数、不进存档 —— C 入口 cosmos_world_space_weather_out 读回，restore 会清掉，存盘的世界回来时它是关的。默认路径与上一版逐位相同：开关不动时，上面那组发射数字不会变。
rkt-s7-title = 这一课教六件事
rkt-s7-ol1-1 = 分离就是重建世界：状态被搬进一个新世界，所以接缝处状态连续，世界不连续。
rkt-s7-ol1-2 = 常质量刚体 + 按比例缩放推力可以精确复现变质量 Δv —— delivered 3 281.189 对 ideal 3 281.195，相对误差 2e-6 —— 但更要清楚这个把戏没有修正哪一项（阻力），而不是假装整个模型精确。
rkt-s7-ol1-3 = 力要在步中点采样。 引擎把一条 AddForce 当成整步常量，步首采样会丢掉约 0.45 % 的 delivered Δv（这是左端点求积偏差，不是物理错误）。改步中点后前两级进到 2e-6 以内。
rkt-s7-ol1-4 = 单一俯仰角飞不了这辆车。 二三级保持"离竖直 85–90°"，二级点火推重比只有 0.72、竖直分量几乎为零， 抵不过 8.4 m/s² 重力场，一次燃烧之内就会再入。上面那张四点表是能让轨道闭合的最小程序， 而且邻域用网格验证过，测试不是卡在关机悬崖边上。
rkt-s7-ol1-5 = 闭环关机不等于燃料耗尽关机。 三级在密切远地点达到 200 km 时关机，于是还剩 24 585 kg / 105 000 kg（23.41 %） 没用完。断言"每级都烧干"对真实发射剖面是假命题； 测试断言的是真的部分（一二级烧干到 1e-9，三级是制导关机）。
rkt-s7-ol1-6 = 单一指数根本不是大气。 现在用的是 US Standard Atmosphere 1976 —— 86 km 以下七层解析气压公式， 86–1000 km 用标准自己发布的表值做对数插值 —— 有意思的是旧曲线两个方向都错：约 15 km 以下单一 H = 8.5 km 指数反而更薄（11 km 低 8 %），再往上则厚得多（20 km 是 1.31 倍、32 km 2.09 倍、 50 km 3.33 倍、71 km 4.01 倍、100 km 17.0 倍），到了轨道上又塌成 0（200 km 薄 3.4 倍、400 km 差九个 数量级）。所以起飞段的阻力账只挪了 16%（18.3 → 15.3 m/s）—— 低空偏薄与高空偏厚在积分里部分抵消 —— 真正的变化落在轨道上：200 km 从 7.40e-11 变成 2.54e-10 kg/m³、400 km 从 4.47e-21 变成 4.63e-12，这就是 enable_drag 在 LEO 从"死代码"变成"真力"的差别。另外引擎里原本有两条扰动路径 （OrbitIntegration::RapierForce 的力注入，以及显式/Verlet/Yoshida 积分器），这次两条都必须换， 现在有守卫测试在它们不再共用同一个密度入口时直接失败。还有一个容易踩的细节：八个解析层基点用的是 位势高度，拿它们直接和"同一几何高度"公布的密度比会看到 0.2–12 % 的差 —— 那是单位约定差，不是模型错。
rkt-s8-title = 把它变成实验
rkt-s8-p1 = 加第四级，看看同样的 10.19 km/s 理想 Δv 能换来多少载荷；或者把目标远地点抬到 400 km，看三级剩余推进剂 一路缩到零；或者把 enable_drag = 0，确认账本正好少掉那 15.3 m/s 的阻力项而轨道几乎不动 —— 然后把目标轨道抬到 300 km，再看这句话什么时候不再成立。
rkt-tag = / 实战测试
rkt-title = 三级火箭入轨
rkt-desc = 一个土星五号量级的三级火箭，从真实质量、推力和比冲出发，用引擎自己的积分与阻力一路飞到 200 km 入轨。

# ---- 尘埃云光谱台 ----
spc-s1-p1 = 把前面几块拼成一个能跑的东西：一个 JVM 程序（DustLab.java）在每步十万条力的负载下推进 SPH 尘云 600 步，开 GPU 管线，并且每 20 帧对一条视线算一次散射光谱。三块能力全部走 JNI —— 粒子管线与 tyndall 光谱面就是对应的 JNI 镜像（fluid* / particlePipeline* / tyndall*，71 个入口，守卫测试在 crates/mps-test/src/jni/jni_pipeline_surface.rs）。
spc-s2-title = 1. 场景：一个世界 + 一池 SPH + 四个力场
spc-s2-p2 = 四个 fluidForceFieldAdd* 返回 long 的场 id（失败是 -1），后续用 fluidForceFieldSetMask / fluidForceFieldRemove / fluidForceFieldCount 管理；persistent = 0 的瞬时场只活一步。
spc-s3-title = 2. 巨量力：力队列（Java 侧共享内存）
spc-s3-p1 = 力队列是"超级多"的正解：Java 做唯一生产者，把 N 条力写进一块共享内存，Rust 一次调用全部消化。
spc-s3-p3 = 每帧填满并发布：
spc-s3-p5 = 队列的硬约束：capacity 必须是 2 的幂且 ≤ 1 << 20；stride 只能是 6 或 7；负载里出现任何 NaN/Inf（连 body_id 一起查）会让整次调用失败并报 ERR_INVALID_ARGUMENT；flags 的 bit 0 是暂停开关；生产者在 Rust 消费期间不能让 head - tail > capacity。
spc-s4-title = 3. 打开 GPU
spc-s4-p2 = reason 就是"为什么没用上 GPU"，别把它当错误吞掉：
spc-s4-t3-h1 = 码
spc-s4-t3-h2 = 含义
spc-s4-t3-r1c1 = 0
spc-s4-t3-r1c2 = 未报告回退原因。首次步进前 CPU 也返回 0，须在步进后读取 gpu 字段确认是否使用了 GPU
spc-s4-t3-r2c1 = 1
spc-s4-t3-r2c2 = 被显式关掉（fluidDisableGpu / worldDisableFluidGpu / particlePipelineDisableGpuGlobally）
spc-s4-t3-r3c1 = 2
spc-s4-t3-r3c2 = 保留位：编译期没编进 GPU（现在不再产生）
spc-s4-t3-r4c1 = 3
spc-s4-t3-r4c2 = 没有可用适配器
spc-s4-t3-r5c1 = 4
spc-s4-t3-r5c2 = 保留位：平台不支持（现在不再产生）
spc-s4-t3-r6c1 = 5
spc-s4-t3-r6c2 = 设备不支持 f64（缺少 shaderFloat64，契约 v2 没有 f32 路径）
spc-s4-t3-r7c1 = 6
spc-s4-t3-r7c2 = 初始化失败
spc-s4-t3-r8c1 = 7
spc-s4-t3-r8c2 = 设备丢失
spc-s4-t3-r9c1 = 8
spc-s4-t3-r9c2 = 粒子数低于阈值
spc-s4-t3-r10c1 = 9
spc-s4-t3-r10c2 = 超出每步预算（max_pairs / max_particles）
spc-s4-t3-r11c1 = 10
spc-s4-t3-r11c2 = 没加载到 GPU 库（找不到、加载失败、或 ABI 版本不符）
spc-s4-t3-r12c1 = 11
spc-s4-t3-r12c2 = 库加载了，但这个后端在这台机器上跑不起来（没驱动、没运行时、设备不受支持）
spc-s4-p4 = GPU 现在是可加载的库，不是编译期开关：mps 自己一个图形栈都不链。宿主在可执行文件目录或 MPS_GPU_LIB 指向的位置找 mps-gpu 调度库；调度库先看 MPS_GPU_BACKEND_LIB 指定的文件或目录，再看可执行文件目录与工作目录，默认先试 mps-cann（昇腾 NPU，3 个 f32 肢模拟 f64），再试 mps-vulkan（Vulkan 原生 f64）。MPS_GPU_BACKEND 只给候选排序，例如 vulkan,cann 让 Vulkan 优先；放上库，这一步就能用设备，不放，每一步都留在 CPU 上并报 reason = 10 —— 同一个二进制，不用重编。设备没有 shaderFloat64 时报 reason = 5，因为契约 v2 不再接受 f32 设备。库放在别处的 JVM 用 gpuRegisterLibrary(path)（或 gpuRegisterLibraryBytes(bytes, name)）注册，gpuCopyBackendName 告诉你生效的是哪个后端。上面这些 reason 正是设计的意义：不再有没编进来这种答案，库缺失必须自己说出来。
spc-s4-p5 = latch 是单向的：fluidDisableGpu（单池）、worldDisableFluidGpu（整世界）、particlePipelineDisableGpuGlobally（进程级）、以及环境变量 RAPIER_GPU=off 任一触发后，再调 fluidSetGpuMode(world, fluid, 0) 会被 ERR_UNSUPPORTED 拒绝。软体管线是同一套语义：softPipelineSetGpuMode / softPipelineSetGpuThreshold，环境变量 RAPIER_SOFT_GPU。
spc-s4-p6 = CI 的 Linux runner 没有 adapter，所以 --all-features 只覆盖"无设备"分支：那边拿到 reason = 3（测试二进制旁边没放 GPU 库时是 10）是正常结论，不是回归。
spc-s5-title = 4. 主循环：力 + 步进 + 光谱
spc-s5-p2 = 顺序很关键：先 fluidStep 再算散射，否则读到的是上一帧的粒子。tyndallSourceAbiVersion() 当前是 2，换版本时先读它再决定参数。只做单次散射时，tyndallSpectralFromWorld 用三通道 sigma 对、没有 orders 参数；标量形式是 tyndallInscatterFromWorld；完整调用 tyndallSpectralFullFromWorld 才多出 orders 与几何因子。加速版 tyndallInscatterFromWorldAccelerated 与标量调用逐位一致。
spc-s6-title = 5. 真正的光谱曲线（Rust 侧）
spc-s6-p1 = JNI 侧的 tyndall 入口给的是三通道 + 多重散射亮度；要"波长 → 散射系数"的谱曲线，用公式层：
spc-s6-p3 = 这条谱曲线的物理含义正好解释了第 4 步为什么把 σ_sca 的蓝端调大：σ ∝ λ^-n，短波散射更强，厚介质就偏蓝、逆光就偏红。想要"更厚更红"的多重散射效果，把 orders 从 3 提到 5~8，代价是线性增长。
spc-s7-title = 6. 这个项目的四个坑
spc-s7-ul1-1 = 力只活一步：rigidBodyConsumeForceQueue 必须在 worldStep 之前；反之写入的力下一帧就没了。
spc-s7-ul1-2 = 队列是共享内存，不是消息队列：容量 2 的幂、stride 只能是 6/7、槽是 f64 所以 handle 要按数值写、非有限值整批失败、head - tail 不能超过容量。
spc-s7-ul1-3 = GPU 开关不是"打开"，是"允许"：AUTO 只是允许探测，最终要看 reason；latch 一旦闭合只能重启进程。
spc-s7-ul1-4 = 光谱读的是世界里的粒子：TYNDALL_SOURCE_FLUID + 流体 id，先步进后算；空云会明确报错而不是返回 0 亮度。
spc-tag = / 实战项目
spc-title = 尘埃云光谱台
spc-desc = 一个世界 + 一池 SPH + 四个力场：从力队列与 GPU 开关，到主循环与真正由 Rust 侧算出的光谱曲线。

# ---- Navigation additions for the migrated chapters ----
nav-tutorial-solar = 八个太阳系
nav-tutorial-rocket = 三级火箭
nav-tutorial-spectrum = 光谱台

# ---- Added by the 2026-12-18 site refresh ----
co-fn-6 = cosmos_hohmann_departure_velocity —— Hohmann 出发燃烧后的在框内速度(不写回刚体,不探测近心点)。
cf-ctl-title = 飞行控制器
cf-ctl-desc = flight/controller.rs —— FlightConfig 固定旋翼与尾桨参数、rotor_omega、flat_plate_area、tail_boom、dt、stations、air_density 与 gravity;FlightController 保存操纵量与主惯量覆盖,并累计步数。cosmos_flight_controller_create 附加并校验配置,初始油门为 0(旋翼停转,set_controls 之前 evaluate / step 会拒绝);cosmos_flight_evaluate 只求值,cosmos_flight_step 推进 n 步并回报最后一步。
ca-ffi-4 = cosmos_world_get_shared_arena_segment_* —— 超过 1 GiB 的分段映射(段数 / 地址 / 大小 / 逻辑起点 / 体基址 / 体容量 / 句柄基址 / 句柄容量);cosmos_world_get_shared_arena_rejected_commands 读回累计拒收命令数。
batch-field-active-events = collider 上启用的 ActiveEvents 位掩码
batch-field-active-hooks = collider 上启用的 ActiveHooks 位掩码
replay-row-events = v2+ 帧尾：event_count，然后每事件 5 槽（kind、colliderA、colliderB、force、maxForce）。
replay-row-scopes = 帧作用域段：scope_count，然后每个作用域 16 槽（id、父帧、父帧相对原点、四元数、角速度、扇区元数据）。
replay-row-attaches = 入帧绑定段：attach_count，然后每个刚体 8 槽（handle、帧 id、权威的入帧位置与速度）。
replay-row-domains = 宇宙域段（仅 v5）：domain_count，然后每个域 27 槽（帧 id、边指数、有无索引标志、96 字节索引的 24 个半字）。
changelog-c8-title = 可加载 GPU 栈（f64）
changelog-c8-desc = 运行时加载的后端共用一套 f64 契约（mps-gpu-abi v2）：Vulkan 在进程内把 WGSL 编译为 SPIR-V，Ascend NPU 经 CANN 以三个 f32 limb 模拟 f64，由 mps-gpu 调度到可用后端。缺少 shaderFloat64 的适配器会被拒绝，绝不退回 f32。

# ---- Tutorial chapters split out of the examples page ----
tut-arena-tag = 实战教程 · 竞技场
tut-arena-title = 竞技场进阶
tut-arena-desc = 把一块 arena 切成 1 GiB 段，并让宿主在三种访问路径之间做选择。
tut-form-tag = 实战教程 · 公式
tut-form-title = 离线公式
tut-form-desc = 不建世界也能算：用 mps-formula 在 Rust 侧离线求轨道周期、改倾角速度增量与天体数据。
tut-pipe-tag = 实战教程 · 管线
tut-pipe-title = 管线与预算
tut-pipe-desc = 先开关再建体：软体管线的预算、步进与单步成本封顶。
tut-qc-tag = 实战教程 · 刚体
tut-qc-title = 查询与角色
tut-qc-desc = 向下打射线找地面，再让第三人称角色自动上台阶、贴地并限制坡度。
tut-vt-tag = 实战教程 · 刚体
tut-vt-title = 载具与触发区
tut-vt-desc = 射线车四轮悬挂，以及门口的一次性触发事件。
tut-fv-tag = 实战教程 · 刚体
tut-fv-title = 破碎与体素
tut-fv-desc = Voronoi 预切块按接触力崩解，以及 byte 区块变成静态地形碰撞体。
tut-er-tag = 实战教程 · 刚体
tut-er-title = 事件与回放
tut-er-desc = 碰撞事件环形缓冲批量取，以及录帧、导出与冷启动回放。
tut-sat-tag = 实战教程 · 太空
tut-sat-title = 卫星轨道
tut-sat-desc = 从 cosmos 世界到一圈低轨：建世界、贴地球引力场、插入卫星、步进一圈并读回。

# ---- Tutorial navigation ----
nav-group-tutorials-rigid = 刚体实战
nav-group-tutorials-space = 太空实战
nav-tutorial-arena = 竞技场进阶
nav-tutorial-formula = 离线公式
nav-tutorial-pipeline = 管线与预算
nav-tutorial-query-character = 查询与角色
nav-tutorial-vehicle-trigger = 载具与触发区
nav-tutorial-fracture-voxel = 破碎与体素
nav-tutorial-event-replay = 事件与回放
nav-tutorial-satellite = 卫星轨道

fl-tag = 实战教程 · 流体
fl-title = SPH 流体与粒子管线
fl-desc = 一个池、一条管线：创建 SPH 粒子云、注册力场、限制单步预算、打开或关闭 GPU 并读出原因，最后把 SoA 状态读回。
fl-intro = 本章沿着 C ABI 的流体入口和对应的 Java 名字走：fluidCreate 与 fluidAddParticle 建池，粒子管线的开关负责配置和观察它的单步，读回接口把粒子云和上一步的报告整列取出。开关只是许可，答案只来自错误槽或报告。
fl-s1-title = 1. 一个池和它的粒子云
fl-s1-p1 = fluidCreate 返回池 id，它是从 0 开始的稠密索引，-1 表示调用被拒绝。h 是以米为单位的平滑半径，k 是状态方程刚度，rho0 是静止密度，mu 是动力黏度，sigma 是内聚系数。池自带重力，因此即使世界重力为零，粒子云也会下落。
fl-s1-p2 = fluidAddParticle 返回粒子索引，失败为 -1。管线在每一步重新读取设置，所以池运行期间也能改限制。max_particles 是粒子云硬上限，超过它的步会被跳过而不是分配，0 表示不设上限。max_cells_per_axis、max_cells 和 max_pairs 必须大于 0，否则调用被拒绝；max_pairs 是单步配对表上限，也是 GPU 预算的两个输入之一。
fl-s1-p3 = 栈模式决定配对阶段布局：0 是每个粒子一个栈，1 是每个网格一个并行栈。两个 CPU 标志分别选择 SIMD 内核和工作线程，为了速度都应保持打开；skip_containment = 0 保留单步的非有限值清扫，只有可信输入才应关闭。
fl-s2-title = 2. 推进这个池
fl-s2-p1 = fluidStep 让一个池前进 dt 秒；dt 必须有限且大于 0，否则返回 false 并置 ERR_INVALID_ARGUMENT。worldStep 也会在刚体管线之后推进世界里的每个流体，所以一帧里不能两者都调：粒子云会前进两次。
fl-s2-p2 = 碰撞耦合正是池要使用 worldStep 的理由：fluidEnableCollision 为每个粒子建一个动态球碰撞体，只有 worldStep 会在刚体步之前把粒子位形同步进这些代理，并在之后把接触后的位形读回。如果只开耦合却用 fluidStep 推进，代理会停在建立时的位形。
fl-s2-p3 = 代理在启用调用发生时按当时的粒子建立。先把整片粒子云加完，或者加了粒子之后再调用一次 fluidEnableCollision；之后新增的 fluidAddParticle 不会扩充代理集合。
fl-s3-title = 3. 力场：一次注册，整池生效
fl-s3-p1 = 四个注册都返回力场 id，失败为 -1，并作用于整个池，因此宿主不必为了重力或风逐粒子循环。持久力场在移除之前每步都生效；瞬态力场只作用一次，并在那一步结束时丢弃。
fl-s3-p2 = 掩码每次调用把一个力场限制到 32 个粒子：u32 的第 i 位对应粒子 i，这个 ABI 没有多字掩码。fluidForceFieldCount 统计已注册的力场，fluidForceFieldTransientCount 统计将在下一步生效的力场，fluidForceFieldClear 清除全部力场，包括持久力场。
fl-s4-title = 4. GPU 开关和它的原因代码
fl-s4-p1 = fluidSetGpuMode 只是许可，不是承诺：AUTO 只允许下一步去探测设备，OFF 从不接触设备。阈值让小的粒子云留在 CPU，因为判定是 particles < min_particles_for_gpu，默认 512。适配器策略默认拒绝软件适配器和虚拟 GPU；它的第三个标志会被接受但忽略，因为契约 v2 没有 f32 路径。
fl-s4-p2 = GPU 是可加载的库，不是编译开关：mps 不链接任何图形栈。调度库 mps-gpu 先打开 mps-cann（昇腾 NPU，用三个 f32 肢模拟 f64），再打开原生 f64 的 mps-vulkan。MPS_GPU_BACKEND 只给候选项排序，从不限制候选，所以没写进列表的后端仍可能运行；MPS_GPU_BACKEND_LIB 钉住一个文件或目录，钉住的选择不会回退到别的后端。
fl-s4-p3 = 库缺失就是 reason 10：同一个二进制，在 CPU 上步进，报告说库不存在或被拒绝。没有 shaderFloat64 的适配器是 reason 5，因为唯一的契约 mps-gpu-abi v2 只接受 f64，绝不降到 f32。要在步进之后读 reason，不要从开关推断。
fl-s4-t-h1 = 代码
fl-s4-t-h2 = 含义
fl-s4-t-r1c1 = 0
fl-s4-t-r1c2 = 没有记录回退原因：上一步在 GPU 上运行，或者池还没步进过、尚未做出决定。
fl-s4-t-r2c1 = 1
fl-s4-t-r2c2 = GPU 计算被开关或某个闩锁关闭。
fl-s4-t-r3c1 = 2
fl-s4-t-r3c2 = 保留：构建时没有 GPU 支持；可加载库的设计让这种情况不再可表示，因此没有东西会产生它。
fl-s4-t-r4c1 = 3
fl-s4-t-r4c2 = 没有适配器满足适配器策略。
fl-s4-t-r5c1 = 4
fl-s4-t-r5c2 = 保留：平台无法承载计算设备。
fl-s4-t-r6c1 = 5
fl-s4-t-r6c2 = 适配器缺少 shaderFloat64，无法执行 f64 内核；契约 v2 绝不回退到 f32。
fl-s4-t-r7c1 = 6
fl-s4-t-r7c2 = 适配器或设备初始化失败。
fl-s4-t-r8c1 = 7
fl-s4-t-r8c2 = 初始化之后设备丢失，或某次提交失败。
fl-s4-t-r9c1 = 8
fl-s4-t-r9c2 = 粒子云数量低于 min_particles_for_gpu。
fl-s4-t-r10c1 = 9
fl-s4-t-r10c2 = 这一步需要的工作内存超过配置的配对预算。
fl-s4-t-r11c1 = 10
fl-s4-t-r11c2 = 没有加载 GPU 库：不存在、不可加载，或被加载器拒绝。
fl-s4-t-r12c1 = 11
fl-s4-t-r12c2 = 库已加载，但这个后端在此无法运行：没有驱动、没有运行时，或设备不受支持。
fl-s4-p4 = 这些闩锁都是单向的：fluidDisableGpu 针对一个池，worldDisableFluidGpu 针对一个世界（包括之后创建的池），particlePipelineDisableGpuGlobally 针对整个进程，另有 RAPIER_GPU=off 环境变量。任一闩锁生效后，用 AUTO 调用 fluidSetGpuMode 会被 ERR_UNSUPPORTED 拒绝，这是错误码 5，不是 reason 5。
fl-s5-title = 5. 把状态读回来
fl-s5-p1 = fluidGetParticle 读取单个粒子的位置、速度和密度；fluidReadParticleState 再加上 SoA 阶段算出的压力。任一输出指针都可以为 null 以跳过该值，超出粒子云的索引是无效参数，而不是截断读取。
fl-s5-p2 = SoA 读取按整列复制：向量选择子 0、1、2 是位置、速度和上一步的加速度，标量选择子 3、4、5 是质量、密度和压力。两者都返回 min(粒子数, 容量)；向量列写入 3 * 容量 个 f64 值，空粒子云返回 0 且不报错。
fl-s5-p3 = fluidGetPipelineStats 描述上一步：粒子数、邻居对、栈压入与弹出、网格数、工作项、通道数、内核调用次数和后端 id。每个配对一次内核调用是文档化的不变量。从未步进过的池没有可描述的一步，因此它的后端报告在第一次步进之前报 CPU 和 reason 0。
fl-s5-p4 = 设备身份遵循同样的规则：只有上一步在设备上运行时 fluidGetGpuDetails、fluidCopyGpuName 和 fluidCopyGpuDriver 才成功，名字和驱动的长度来自 name_bytes 与 driver_bytes，都包含结尾的 NUL。fluidCopyCpuReason 返回可读的回退文本，没有回退时为空。
fl-s6-title = 6. 易错点
fl-s6-ul1-1 = 每帧只有一个推进者：fluidStep 和 worldStep 都会推进每个池，一帧里都调就会让粒子云前进两次。池与刚体耦合时用 worldStep，池是唯一仿真对象时用 fluidStep。
fl-s6-ul1-2 = 耦合必须用 worldStep：代理只在它内部同步，单用 fluidStep 会忽略地形。
fl-s6-ul1-3 = 代理集合是快照：它只覆盖调用 fluidEnableCollision 时已存在的粒子。
fl-s6-ul1-4 = GPU 开关是许可：fluidGetBackend 是唯一答案，闩锁之后请求 AUTO 会得到 ERR_UNSUPPORTED（错误码 5），它与 reason 5 数字相同但含义不同。
fl-s6-ul1-5 = 瞬态力场被一步消耗；持久力场留到被移除；掩码每次覆盖 32 个粒子。
fl-s6-ul1-6 = 超过 max_particles 的步会被跳过而不是分配，网格或配对的零限制会被拒绝，所以要给真实数值。
fl-s6-ul1-7 = SoA 读取是 min(粒子数, 容量)：缓冲区偏小只会截断整列，不会失败。
jt-tag = 实战教程 · 关节
jt-title = 关节与铰接
jt-desc = 用冲量关节或多体关节把两个刚体连起来：七种构建器类型、锚点、限位与马达、状态如何读回，以及一扇绕铰链摆动的门。
jt-intro = 一个关节由一个构建器和两个刚体句柄组成。构建器携带与类型相关的一切，例如一个轴、一个静止长度、一对刚度系数，插入时它会被消耗掉。本页把一个关节从构建器一直走到状态读回，再求解一扇绕铰链摆动的门。这里出现的每个入口，都由生成的 C 头文件或已发布的 Java 类 MPSNative 声明。
jt-s1-title = 两条路径，一个构建器
jt-s1-p1 = 有两种求解器可以连接刚体。冲量关节以关节空间约束行的形式进入约束求解器，由 world_insert_impulse_joint 创建。多体关节属于运动方程的一部分，保有自己的广义坐标，由 world_insert_multibody_joint 创建。两者接收同一个关节构建器，所以一种关节类型只需写一次。
jt-s1-p2 = 类型标签是一个共享的数字：C 构建器、Java 构建器以及共享内存竞技场发布的记录都用它，因此宿主只需读写一套编号。
jt-s1-tab1-h1 = 类型标签
jt-s1-tab1-h2 = 构建器接收什么
jt-s1-tab1-h3 = 关节留下什么自由度
jt-s1-tab1-r1c1 = 0 固定
jt-s1-tab1-r1c2 = axis、b 与 c 都被忽略
jt-s1-tab1-r1c3 = 没有：两个刚体被焊在一起
jt-s1-tab1-r2c1 = 1 旋转
jt-s1-tab1-r2c2 = axis：铰链方向，不能为零
jt-s1-tab1-r2c3 = 绕该轴的一个转动
jt-s1-tab1-r3c1 = 2 滑动
jt-s1-tab1-r3c2 = axis：滑动方向，不能为零
jt-s1-tab1-r3c3 = 沿该轴的一个平移
jt-s1-tab1-r4c1 = 3 绳索
jt-s1-tab1-r4c2 = b：最大距离；不使用轴
jt-s1-tab1-r4c3 = 距离不超过 b
jt-s1-tab1-r5c1 = 4 弹簧
jt-s1-tab1-r5c2 = b 刚度，c 阻尼，axis.x 静止长度
jt-s1-tab1-r5c3 = 由弹簧维持的距离
jt-s1-tab1-r6c1 = 5 球窝
jt-s1-tab1-r6c2 = axis、b 与 c 都被忽略
jt-s1-tab1-r6c3 = 三个转动：球窝连接
jt-s1-tab1-r7c1 = 6 轮
jt-s1-tab1-r7c2 = b 悬挂刚度，c 阻尼，axis.x 悬挂轴
jt-s1-tab1-r7c3 = 悬挂行程加上车轮自转
jt-s1-p4 = 其他情况都属于通用关节：generic_joint_builder_create 接收一个 JointAxesMask 位掩码，表示要锁定的轴；它没有 Java 入口，所以 JNI 宿主从上面七个标签中选一个。
jt-s1-p5 = C 名与 Java 名只是拼写不同，两次调用做的是同一件事。Java 表面没有通用构建器、批量调用和轴状态读取器的入口。
jt-s1-tab2-h1 = C 入口
jt-s1-tab2-h2 = MPSNative 入口
jt-s1-tab2-r1c1 = joint_builder_create
jt-s1-tab2-r1c2 = jointBuilderCreate
jt-s1-tab2-r2c1 = world_insert_impulse_joint
jt-s1-tab2-r2c2 = worldInsertImpulseJoint
jt-s1-tab2-r3c1 = world_insert_multibody_joint
jt-s1-tab2-r3c2 = worldInsertMultibodyJoint
jt-s1-tab2-r4c1 = world_joint_limits_out
jt-s1-tab2-r4c2 = worldJointLimitsOut
jt-s1-tab2-r5c1 = world_remove_impulse_joint
jt-s1-tab2-r5c2 = worldRemoveImpulseJoint
jt-s1-p7 = 失败哨兵按表面而异。返回打包冲量关节句柄的 C 入口报 0，Java 入口报 -1，而活着的句柄永远不会是 0，因为原始编码是打包后的代号与序号再加一。多体插入在 C 侧报 u64::MAX，到了 Java 同样是 -1。多体读取器改为返回 NaN，并把原因留在 abiLastErrorCode。
jt-s2-title = 构建、插入、移除
jt-s2-p1 = 构建器寿命很短：创建它，设置该类型需要的东西，插入它，然后就不要再碰它。下面是头文件中声明的 C 入口。
jt-s2-p2 = 锚点是唯一的几何输入。每个锚点是一个刚体局部坐标系中的点，刚体 1 用局部锚点 1，刚体 2 用局部锚点 2，插入时两者必须指向同一个世界点。不一致不算错误，它会在第一步变成一次拉扯。
jt-s2-p3 = 无论成功还是失败，插入都会消耗构建器，所以之后不能再销毁该指针。只有空构建器会被放过，此时报 ERR_NULL_POINTER。重复销毁，或在插入之后销毁构建器，都会被 ERR_INVALID_ARGUMENT 拒绝，而不会把同一块分配释放两次。
jt-s2-p4 = 两个刚体的顺序不是装饰：关节坐标衡量的是刚体 2 相对刚体 1 的状态，所以交换句柄会翻转该关节上每个角度与每个马达目标的正负号。
jt-s2-p5 = 移除只有一次调用，返回 Bool。除非这对刚体本来就不动，否则把 wake_up 传为真，然后丢掉句柄，因为已移除的关节不会再被读取器找到。销毁世界会连同其中所有关节一起带走。
jt-s3-title = 限位与马达
jt-s3-p1 = 限位是一对数值，最小值与最大值；马达是一个目标。构建器对两者都接收一个轴参数，但每种关节类型把自己的那一对固定在某个槽位上，所以轴参数只对球窝类型起作用。
jt-s3-tab1-h1 = 关节类型
jt-s3-tab1-h2 = 这一对落到的槽位
jt-s3-tab1-r1c1 = 旋转
jt-s3-tab1-r1c2 = AngX，无论传入哪个轴
jt-s3-tab1-r2c1 = 滑动
jt-s3-tab1-r2c2 = LinX
jt-s3-tab1-r3c1 = 球窝
jt-s3-tab1-r3c2 = 调用时传入的那个轴
jt-s3-tab1-r4c1 = 绳索
jt-s3-tab1-r4c2 = LinX，范围从 0 到最大距离；设置器被忽略
jt-s3-tab1-r5c1 = 轮
jt-s3-tab1-r5c2 = LinY，范围从 0 到静止长度；设置器被忽略
jt-s3-tab1-r6c1 = 固定与弹簧
jt-s3-tab1-r6c2 = 没有槽位；限位被忽略
jt-s3-p3 = 因此读取器返回一个掩码加六对数值，而掩码位未置位的槽位里存着求解器忽略的默认值。要检查掩码，而不是因为一对数值看起来范围合理就当成真的限位。
jt-s3-p4 = 马达也落在同一套按类型固定的槽位上。速度马达存成刚度 0、阻尼等于传入的系数，位置马达存下传入的刚度与阻尼，而存下来的 model 字段说明该按哪一种解释。
jt-s3-p6 = 运行时 world_joint_set_motor 就地改写某一个轴，永远写你指定的那个轴，并且永远按力模型解释，这也是它比构建器多一个最大力的原因。一次调用里读写许多关节的批量变体只在 C 上有。
jt-s3-p7 = 多体路径补上了执行器需要的东西。world_multibody_joint_set_motor 设置目标与刚度，world_multibody_joint_set_spring_damping 单独设置阻尼系数，world_multibody_joint_brake 清掉刚度、只留阻尼。最后这个正是会弹回目标的伺服与真正停住的关节之间的区别。
jt-s4-title = 读取关节状态
jt-s4-p1 = 在冲量路径上，权威坐标属于关节而不是刚体：world_joint_axis_state 为一个轴写出一个弧度或米值。它返回 Bool，且没有 Java 入口，所以 JNI 宿主改为读刚体位姿，或把这个关节换到多体路径。
jt-s4-p3 = 两张表都只在成功时写入，并报告填了多少个双精度值：限位是 13 个，即一个掩码加六对；马达是 37 个，即一个掩码加六行、每行六个。返回 0 表示世界为空、缓冲区为空或关节未知，具体是哪种由错误槽说明。
jt-s4-p4 = 同样两张表也在 Java 表面上，调用需要一个 13 或 37 个双精度值的 Arena。铰链角度在那里没有暴露，所以它来自刚体旋转：绕 +y 的旋转，其角度等于四元数的 j 除以 w 的反正切的两倍。
jt-s4-p6 = 对成对连接的刚体，刚体的角速度不是答案。多体路径每一步都会用求解结果覆盖刚体速度，所以 world_multibody_joint_get_velocity 与 world_multibody_joint_get_coordinate 才是那里唯一的权威读法，两者失败时返回 NaN，原因在错误槽。
jt-s4-p7 = 共享内存宿主不需要这些读取器。竞技场为每个关节发布一条 128 字节记录，带上类型标签与自由轴数量；无论刚体容量多大，它最多发布 MPS_CORE_MAX_JOINTS 条记录，即 16384 条，因为一个场景的关节数可以多于刚体数。
jt-s5-title = 一扇绕铰链摆动的门
jt-s5-p1 = 场景：铰链线上一个固定门框，一块一米宽、两米高并挂在它上面的门板，向下的重力，以及一个绕 +y 的旋转关节，带 90 度限位和速度马达。世界里没有别的东西。
jt-s5-p2 = 锚点就是全部诀窍。门框正好在铰链上，所以它的锚点是自己的原点；门板在铰链右边半米，所以它的锚点在自己坐标系里是左边半米。在第一步之前把两者放好，关节就不会出声。
jt-s5-p4 = 马达以 0.6 弧度每秒转动门板，约每秒 34 度，直到那对限位把它停住。具体数字会随构建配置和平台变化，重要的是趋势。
jt-s5-p5 = 要把这个场景长成一条链，保留套路、换掉类型：布娃娃是一串旋转或球窝关节，每节一个，锚在两节相接处，限位范围要宽到不至于不像人体。如果整条链就是那个物体，softArticulationCreate 一次调用就建好各节及其旋转关节，softArticulationLinkHandle 按节返回刚体句柄。
jt-s5-p6 = 不再需要这扇门时，先移除关节再销毁世界。移除关节会把两个刚体留在原地，任其自由下落。
mm-tag = / 实战教程
mm-title = 材料力学与疲劳
mm-desc = 一层无状态的材料力学计算器 —— 应力、屈服、S-N 疲劳、Miner 损伤与断裂韧度 —— 由 Java 宿主通过 24 个 JNI 入口驱动，并以一个承受循环载荷的支架作为实战示例。
mm-intro = 引擎没有针对固体的本构时间积分器：材料力学是一层无状态计算器。24 个 C 入口、对应的 24 个 JNI 名称以及它们背后的纯函数，输入 SI 单位，返回一个数。本页让一个钢质支架从循环载荷依次走到屈服校核、Goodman 修正后的疲劳寿命、Miner 损伤累积与裂纹尖端应力强度，并给出调用这一切的宿主循环。
mm-s1-title = 1. 模型：纯函数与一个输出槽
mm-s1-p1 = 这一族的每个入口形状相同：标量进，一个 double 指针出，返回 Bool。没有 WorldHandle，没有刚体，也不步进。公式在 mps-formula 的 material_mechanics 里，mps-core 只用 ffi_guard 与 ffi_scalar 包一层，所以 Rust 调用与 JNI 调用返回同样的位。
mm-s1-p2 = 输入是 SI 单位：所有应力、模量与韧度用 Pa，所以 50 MPa m^0.5 就是 50e6；所有长度用 m；载荷与力矩用 N 与 N·m；寿命用循环数；温度用 K。返回 false 意味着 out 指针为空、输入超出定义域、或计算结果不是有限值；abiLastErrorCode 区分这三种情况，而此时 out 槽保持原值。
mm-s1-p3 = 有两个公式函数没有 C 入口：lame_mu 就是剪切模量的恒等返回，plane_stress_stiffness 返回 Q11、Q12、Q66 三元组。宿主若需要它们，应链接 Rust crate 而不是 cdylib。
mm-s2-title = 2. 应力与应变：从载荷到张量
mm-s2-p1 = 胡克定律有两个方向：hookes_law_uniaxial 接收应力与 E，返回应变；stress_from_strain 接收 E 与应变，返回应力。各向同性常数由 E 与泊松比 ν 得到：G = E/(2(1+ν))，K = E/(3(1-2ν))，λ = Eν/((1+ν)(1-2ν))。
mm-s2-p2 = 梁的弯曲应力是 σ = M c / I：M 来自你自己的静力学，入口不会替你构造载荷工况；c 是到中性轴的距离，I 是截面二次矩。对一般的三维应力状态，把六个张量分量交给 von_mises_stress 或 principal_stresses，后者按降序返回 σ1、σ2、σ3；Tresca 剪应力入口只需要 σ1 与 σ3。
mm-s2-p3 = 六分量的 von Mises 入口在根号内为负时直接拒绝，而不是返回 NaN；主应力求解器显式处理三个根相等的静水状态；两者宁可返回 false 也不返回非数。对支架的单轴弯曲，张量只有峰值正应力，其余五个分量全为零，所以等效应力就等于该峰值。梁这一组还带简支梁跨中集中载荷挠度、Euler 屈曲载荷与长细比；支架是悬臂梁，只有弯曲应力对它适用。
mm-s3-title = 3. 屈服与安全系数
mm-s3-p1 = von_mises_yield_check 返回利用比 σ_vm / σ_y：小于 1 截面处于弹性，等于或大于 1 就屈服。对外报的安全系数是这个比的倒数，而不是这个比本身。tresca_yield_check 返回 |σ1 - σ3| / σ_y，是最大剪应力准则下的同一套约定；tresca_shear_stress 返回 |σ1 - σ3| / 2。
mm-s3-p2 = 在单轴弯曲下两个准则完全一致，因为都退化为峰值正应力。它们的最大差异是 2/sqrt(3) = 1.1547，而且需要第三主应力不为零：纯剪切时 von Mises 给出 1.732 τ，Tresca 给出 2 τ，所以 Tresca 更保守。
mm-s3-p3 = 交给屈服校核的是峰值，也就是平均加幅值。入口无法知道符号约定：它比较的是量值，所以压缩峰值按正数传入。非正的屈服应力会被拒绝，负的等效应力同样被拒绝。
mm-s4-title = 4. 疲劳：S-N 曲线、平均应力与损伤
mm-s4-p1 = Basquin 关系就是 S-N 曲线：σ_a = σ_f' (2 N_f)^b。basquin_cycles_to_failure 把它反解为 N_f = 0.5 (σ_a / σ_f')^(1/b)，并要求 b < 0 且幅值为正；basquin_stress_amplitude 则在给定寿命时正向求幅值。式中的 2 是每循环两个反向的约定，因此按反向数给出的系数可以直接沿用。
mm-s4-p2 = 拉伸平均应力会消耗寿命。goodman_correction 返回造成同样损伤的全反向幅值：σ_a,eq = σ_a / (1 - σ_m / σ_uts)，拉伸平均应力使它大于 σ_a，压缩平均应力使它变小。这项检查只确认 σ_uts 为正：平均应力等于 σ_uts 时除零，标量包装层会拒绝非有限结果；平均应力大于 σ_uts 时返回负的有限幅值，随后被 Basquin 入口拒绝。把非正的修正幅值当作没有寿命，而不是当作谱数据的错误。
mm-s4-p3 = Miner 法则把各段比值相加：D = sum(n_i / N_fi)。miners_damage 一次接收整个数组，所以入口无状态，分段计数器由宿主保存。比值必须有限且非负；C 入口还会拒绝 count 为 0，以及超过 1 000 000 的 count（报 ERR_CAPACITY），尽管公式函数对空切片返回 0。
mm-s4-p4 = 在屈服点以下，Basquin 就是全部。超过屈服点后塑性部分开始起作用，coffin_manson_strain_amplitude 给出 Coffin-Manson 曲线：ε_pa = ε_f' (2 N_f)^c，其中 c 为负。两条曲线是彼此独立的入口；ABI 里没有任何东西把它们合成一个应变-寿命模型。
mm-s5-title = 5. 断裂：应力强度与断裂韧度
mm-s5-p1 = 线弹性断裂力学把裂纹换算成应力强度：ki_center_crack 对无限大板中半长为 a 的中心裂纹给出 K_I = σ sqrt(π a)，ki_edge_crack 对长度为 a 的边缘裂纹给出 K_I = 1.12 σ sqrt(π a)。单位是 Pa m^0.5，所以手册里的 50 MPa m^0.5 就是 50e6。
mm-s5-p2 = fracture_check 返回 K_I / K_IC：小于 1 裂纹稳定，等于或大于 1 就扩展。critical_crack_length 反解中心裂纹公式：a_c = K_IC^2 / (π σ^2)，并拒绝零应力；它不带几何因子，所以对边缘裂纹，同样的韧度在 a_c / 1.12^2 处到达，约为返回值的 80%。
mm-s5-p3 = 两个入口都假设小范围屈服与板内直裂纹，不能替代有限元 J 积分。它们给宿主的是每个载荷块一个廉价筛查数，而损伤循环正好需要这个。
mm-s6-title = 6. 实战：循环载荷下的支架
mm-s6-p1 = 支架是一根 0.40 m 的悬臂梁，截面为 20 mm 乘 60 mm 的矩形，因此 I = 0.02 乘 0.06 的三次方除以 12 = 3.6e-7 m^4，c = 0.03 m。材料为钢：E = 200 GPa，泊松比 0.3，屈服 600 MPa，抗拉极限 800 MPa，K_IC = 50 MPa m^0.5，Basquin 的 σ_f' = 1200 MPa，b = -0.09。
mm-s6-p2 = 载荷是作用在自由端的机器驱动力，分两块：0 到 12 kN 作用 2 000 000 次循环，然后 0 到 10 kN 作用 8 000 000 次循环。每块都拆成平均与交变两部分，先变成根部弯矩 M = P L，再由弯曲入口变成应力，所以这个循环就是静力学加上前面那些入口。
mm-s6-p3 = 一次运行输出：
mm-s6-p4 = 第一块峰值 400 MPa，利用比 0.667（安全系数 1.5），Goodman 修正后的幅值 266.7 MPa，Basquin 把它换成 9.055e6 次循环。同样的 200 MPa 幅值若没有平均应力可以撑 2.214e8 次循环，所以 200 MPa 的平均应力让寿命缩短约 24 倍。
mm-s6-p5 = 第二块峰值 333.3 MPa，寿命 1.252e8 次循环。Miner 把两个比值相加：0.2209 + 0.0639 = 0.2848，所以支架已用掉常规寿命的 28.5%。根部 2 mm 长的边缘裂纹给出 K_I = 35.51 MPa m^0.5，为 K_IC 的 0.71；临界长度按中心裂纹入口算是 4.97 mm，乘上 1.12 的边缘因子后是 3.96 mm。
mm-s6-ul1 = 入口从不提醒屈服：即使应力远高于 σ_y，弹性公式照样返回数值。相信疲劳寿命之前先看屈服利用比，因为从塑性峰值外推的 Basquin 不是寿命预测。
mm-s6-ul2 = 按构造，损伤与路径无关。Miner 法则看不出压后拉过载比拉后压更糟；它只是一条线性记账规则，0.285 是已消耗寿命的估计，不是实测的失效概率。
mm-s6-ul3 = 裂纹数字与屈服校核用同一个峰值应力，这是保守选择：疲劳裂纹按应力范围扩展，但最终断裂校核要按谱中的最大载荷来算。
mm-s6-ul4 = 这一族里没有任何有状态的东西，所以调用顺序自由；宿主可以一趟算完整个谱再交给 Miner 一个数组，也可以在载荷变化后单独重算某一块而不碰引擎状态。
mm-s6-ul5 = false 不是一个小数值：它意味着输入超出了定义域，所以要根据布尔值分支并读 abiLastErrorCode，而不是继续使用 out 槽里的旧值。
nav-tutorial-joints = 关节与铰接
nav-tutorial-fluid = 流体与粒子
nav-tutorial-material = 材料与疲劳
nav-tutorial-maneuver = 轨道机动

mn-tag = // 教程 · 变轨
mn-title = 轨道机动：从近地轨道到地球同步轨道
mn-desc = 一次完整的 mps-cosmos 霍曼转移实战：搭好二体世界，用公式入口算出转移预算，通过 arena 打出两次冲量，再从状态入口读回新轨道。
mn-s1-title = 1. 轨道搭建
mn-intro = 本章让一颗卫星从 7 000 km 圆轨道飞到地球同步轨道，并让每个数字都可追溯：地球质点引力场驱动运动，卫星以圆轨道速度起步，在打出任何冲量之前先把解析预算与引擎自己的转移入口对一遍。
mn-s1-p2 = 这个世界按二体问题搭建：cosmos_world_set_central_body 把地球（编号 3）设为诊断用的中央天体，cosmos_world_add_celestial 用 0 阶球谐注册积分器真正读取的引力场。0 阶就是质点；2 阶及以上会带上 J2，密切轨道根数就会围绕解析预算摆动。
mn-s1-p3 = 初值就是圆轨道状态：在 7.0e6 m 处圆轨道速度为 sqrt(3.986004415e14 / 7.0e6) = 7 546.05 m/s，所以卫星的径向速度为零。积分器是 Yoshida4，步长 1 s，单步硬上限 10 s；本页四段 C 代码拼起来就是一个完整程序，最后销毁世界。
mn-s2-title = 2. 解析转移预算
mn-s2-p1 = 霍曼转移是椭圆上的两次切向冲量：近日点在停泊半径 r1，远日点在目标半径 r2。转移半长轴 a_t = (r1 + r2) / 2，由 vis-viva 得到两端速度 v_p = sqrt(mu (2/r1 - 1/a_t)) 与 v_a = sqrt(mu (2/r2 - 1/a_t))。出发冲量为 v_p - sqrt(mu/r1)，到达冲量为 sqrt(mu/r2) - v_a。
mn-s2-p2 = 取 r1 = 7.0e6 m、r2 = 4.2164e7 m、mu = 3.986004415e14 m^3/s^2，得到：圆轨道速度 7 546.05 与 3 074.67 m/s，转移轨道两端速度 9 882.85 与 1 640.73 m/s，出发冲量 2 336.80 m/s，圆化冲量 1 433.93 m/s，合计 3 770.73 m/s，转移时间 pi sqrt(a_t^3 / mu) = 19 178.15 s，即 5.327 h。转移轨道偏心率 (r2 - r1) / (r2 + r1) = 0.71524。这些都是解析值，不是测量值。
mn-s2-p3 = 发布的 C 入口是 space_hohmann_transfer 与 cosmos_hohmann_departure_velocity：前者把 delta_v1、delta_v2、total_delta_v 和 transfer_time 填进 HohmannTransfer，后者沿当前速度加上 delta_v1 并返回点火后的速度，不写任何刚体。两者都必须复现上面的数字；对不上说明 mu 或半径取错，而不是需要调参。转移公式在 rigid_body.h；cosmos 这层只补上速度方向。
mn-s2-p4 = 预算算的是速度，不是推进剂。比冲取 320 s 时，3 770.73 m/s 对应的质量比为 exp(3 770.73 / (320 * 9.80665)) = 3.3254，所以 5 000 kg 的卫星到达时只剩 1 503.6 kg。干质量必须低于这个值，1 000 kg 干质量留下 503.6 kg 余量。火箭方程对应公式层入口 space_tsiolkovsky_delta_v，真正消耗质量的有限点火步是 cosmos_rocket_burn_step。
mn-s3-title = 3. 点火循环
mn-s3-p1 = 两次点火都是质量乘 delta-v 的冲量，通过共享 arena 写成 CommandType 4（ApplyImpulse）。arena 的 body 列是 arena 索引，不是打包后的刚体句柄；这个世界只有一个动力学刚体，所以索引是 0。握手是强制性的：flags 的第 16..32 位必须声明命令协议版本 3，缺了声明，环里的每条命令都会被拒绝。
mn-s3-p2 = 出发冲量是 5 000 乘 2 336.7958 = 11 683 979 N s，方向沿速度。随后滑行等径向速度变号：在近日点 r 点乘 v 为零，向外飞时转正，过远日点后转负；循环先记下已经爬升，再在第一次非正的 r 点乘 v 处停下。这大约是 9 589 个 1 s 步；第一步之后，被拒命令计数器必须仍然是零。
mn-s3-p3 = 圆化冲量按实际到达的半径计算，而不是照抄教科书里的 4.2164e7 m：读出 r，算 sqrt(mu/r)，减去当前速度，再沿速度方向乘上质量。这个选择消掉了最大的误差源，因为离散的远日点检测最多会晚一整个步长。
mn-s3-note = arena 冲量是瞬时且无质量的：它不消耗推进剂。真正的有限点火请用 cosmos_apply_body_burn，它执行火箭点火步，写入新质量与新速度，并把冲量摊到 dt 上；这时上面的预算就是下界，而不是能精确命中的计划。
mn-s4-title = 4. 读回轨道
mn-s4-p1 = 单个刚体各一次调用：cosmos_body_translation_out 与 cosmos_body_linvel_out 各填一个 Vec3。多个刚体也只有一次调用：cosmos_world_dynamic_body_snapshot 为每个刚体写 7 个 f64，位置加四元数 i j k w，并返回写入个数。快照不含速度，所以拼状态向量仍需线速度入口。
mn-s4-p2 = 只包含 rigid_body.h 的编译单元里，space_state_to_elements 把该状态和 mu 变成半长轴、偏心率、倾角、升交点赤经、近地点幅角和真近点角；本页的飞行程序同时包含 cosmos.h，两个头都 typedef struct Bool、不能进同一个编译单元，所以它用 vis-viva 与偏心率向量内联算同样的量。cosmos_mean_motion 再把半长轴变成 n，2 pi / n 就是周期。圆化之后，读回应给出 a = 4.2164e7 m、e 最多几个 10^-4、i = 0，周期 86 163.6 s，与一个恒星日相差不到一秒。
mn-s4-p3 = 要读根数，不要只读半径：单看一个半径，分不清圆轨道和恰好经过该半径的转移轨道。偏心率才是第二次点火是否真的圆化的检验。如果 arena 的被拒命令计数器不是零，先修好协议声明，再相信任何根数。
mn-s5-title = 5. 变平面与兰伯特变体
mn-s5-p1 = 在速度 v 下改变倾角 di 的代价是 2 v sin(di/2)。同样是 28.5 度，在 7 546.05 m/s 的停泊速度下要 3 714.97 m/s，而在 3 074.67 m/s 的同步速度下只要 1 513.68 m/s；这个比例就是变平面要尽量放高的原因。
mn-s5-p2 = 把变平面并进远日点圆化更便宜：由余弦定理 sqrt(v_a^2 + v_c^2 - 2 v_a v_c cos di) = 1 810.75 m/s，于是整个任务为 2 336.80 + 1 810.75 = 4 147.55 m/s，而不是 2 336.80 + 1 433.93 + 1 513.68 = 5 284.41 m/s，节省 1 136.86 m/s。
mn-s5-p3 = 这两个闭式都是公式层入口：plane_change_delta_v 计算第一个，combined_maneuver_delta_v 计算第二个并返回出发 delta-v、远日点合并 delta-v 及其和。两者都没有 C 或 JVM 出口，所以 C 宿主要么从 Rust 调公式层，要么自己算这两个表达式。
mn-s5-p4 = 兰伯特求解器是另一种转移方式：给它两个位置、固定的飞行时间、mu 和顺行标志，lambert_universal_variable 返回出发与到达速度。它同样没有 C 或 JVM 出口；这一族里唯一的 C 入口是 space_lambert_time_elliptic，只回答椭圆弧的飞行时间。代码里的四分之一圆是求解器自己的测试用例：单位半径、单位 mu、dt = pi/2，返回两端各一个单位圆速度。
mn-s6-title = 6. 易错点
mn-s6-li-1 = 冲量的单位是 N s，不是 m/s：同样是 1 000 N s，在 5 000 kg 卫星上只买到 0.2 m/s，在 1 000 kg 卫星上能买到 1 m/s，所以每次质量变化后都要重算冲量。
mn-s6-li-2 = arena 命令的目标是 arena 索引，不是句柄。只有一个动力学刚体时索引是 0；更多刚体时，写命令前先把打包句柄经句柄映射换成索引。
mn-s6-li-3 = 命令协议版本 3 是声明，不是默认值。没有 flags 握手，每次冲量都会被拒绝，被拒计数上升，而轨道会悄悄停在原处。
mn-s6-li-4 = 转移时间是椭圆周期的一半，不是整个周期。19 178.15 s 是从近日点到远日点；再加一个完整周期会多等 19 178.15 s，等到的是往回飞的卫星。
mn-s6-li-5 = 预算假设的是 0 阶模型。2 阶及以上会加上 J2，这一项是保守力，能量大致不变，但密切根数会摆动；所以比较转移结果时要用你实际配置的同一个引力场。
mn-s6-li-6 = 瞬时冲量不消耗推进剂，所以 arena 路径要配上火箭方程。cosmos_apply_body_burn 是有限点火路径：它写入质量与速度，当点火时间相对轨道周期不可忽略时，它才是诚实的选择。
mn-s6-li-7 = 变平面在速度最慢处最便宜。28.5 度在近地轨道要 3 714.97 m/s，在地球同步轨道要 1 513.68 m/s，并入远日点点火后与圆化合计 1 810.75 m/s。

cl-tag = 实战教程 · 布料
cl-title = 布料：粒子网格与风中的旗
cl-desc = 用粒子与距离约束搭出一张布，钉住两个角，加入弯曲、自碰撞与风，读取状态，最后得到一个可直接运行的旗面场景。
cl-intro = 布料是软体的一种特例：一张二维粒子网格，相邻粒子之间用距离约束连接，钉住的粒子把布料挂在世界上，风与重力作用在其余粒子上。本页从零搭出这张网格，选定求解器，加入弯曲与自碰撞，最后给出完整场景。
cl-s1-title = 1 · 粒子与边
cl-s1-p1 = 布料是规则网格：cols 乘 rows 个粒子，索引按行优先，即 row 乘 cols 加 col；每个粒子与右邻和下邻用一条距离约束相连。约束的静止长度是添加那一刻两个粒子之间的距离，所以先把网格摆平再连边。
cl-s1-p2 = 钉住是粒子自身的属性，不是额外的关节：给顶部两个角传 pinned 等于 1，它们就获得无限质量。被钉住的粒子会忽略 mass 参数，该值既不校验也不使用；自由粒子则必须得到有限且大于零的质量。
cl-s1-p3 = 这些边是 XPBD 距离约束，所以添加之前先把软体切到模式 1。每次添加都会把 compliance 存到那一条边上：0 表示刚性。
cl-s1-p4 = 失败用返回值表示：粒子或软体返回 -1，布尔接口返回 false，具体原因在 abiLastErrorCode 里。
cl-s2-title = 2 · 求解器与唯一的一步
cl-s2-p1 = 新建的软体默认在 MassSpring 模式，距离约束属于 XPBD 路径：用 softBodyConfigureSolver 把模式设为 1，再添加边。这个模式是软体状态的一部分，真正执行求解的是每个世界步里的同一套上游 XPBD 求解。
cl-s2-th1 = 选择
cl-s2-th2 = 含义
cl-s2-r1c1 = MassSpring，模式 0
cl-s2-r1c2 = 软体创建后的默认模式。用 softBodyAddSpring 添加胡克弹簧，参数是刚度与阻尼；这些弹簧和距离约束一样，作为边进入同一次求解。
cl-s2-r2c1 = XPBD，模式 1
cl-s2-r2c2 = 用 softBodyAddDistanceConstraint 添加带 compliance 的距离约束。iterations 必须大于零，compliance 必须是有限且不小于零的值。
cl-s2-r3c1 = 刚性布料
cl-s2-r3c2 = 选 XPBD，把 compliance 放到 0。位置投影在高刚度下仍然稳定，而一个极大的弹簧常数需要小得多的时间步。
cl-s2-r4c1 = 步进
cl-s2-r4c2 = 每步只有一次求解，由 worldStep 对世界里的每个软体执行。softBodyStepMassSpring 与 softBodyStepImplicit 只是保留入口，调用会返回错误码 5。
cl-s2-p2 = 所以每个软体都没有单独的步进函数：求解需要整个世界的状态，保留入口会直接拒绝，而不是背着宿主只推进一个软体。
cl-s3-title = 3 · 柔度、弯曲与阻尼
cl-s3-p1 = compliance 是单条边的柔软度：0 让投影变硬，值越大越容易被拉伸。它按约束逐条保存，当前后端会把它换算成边的软度，所以不必用巨大的弹簧常数或极小的时间步去换刚性。
cl-s3-p2 = 弯曲不是新的元素。给一条折线加一条距离约束，例如每个网格单元的两条对角线，同一次求解就会抵抗折叠。softBodyAddBending 是这种边的便捷形式，它以 compliance 0 添加；要更软的折痕，可以事后调整，或直接用带非零 compliance 的距离约束添加对角线。
cl-s3-p3 = 设置接口用插入序号定位约束；添加接口返回布尔值，不返回序号。结构边先加，数量是 rows 乘 (cols 减 1) 与 cols 乘 (rows 减 1) 之和，这个数就是第一条弯曲边的序号。
cl-s3-p4 = 阻尼在每个自由粒子上把速度乘以 1 减 d，d 取值从 0 到小于 1。substeps 是在基础求解之后追加的投影轮数，不是把 dt 切细；引擎最多接受 4，并拒绝 0。
cl-s4-title = 4 · 风与自碰撞
cl-s4-p1 = 风是作用在每个自由粒子上的恒定加速度，单位是米每二次方秒，外加上线性阻力：阻力等于负的质量乘 drag 再乘速度，drag 的单位是每秒。钉住的粒子完全不受影响。
cl-s4-p2 = 自碰撞把每个自由粒子看成一个球：任意两个粒子中心距离小于两倍半径时会被推开，但已经由距离约束相连的一对除外。粗相用空间哈希，所以不会逐对比较全部粒子。
cl-s4-p3 = 半径要按间距取。这张网格的相邻与对角粒子都已有边，所以间距 0.25 米时取 0.1 米，布面只有真正折叠到 0.2 米以内才发生碰撞；两倍半径一旦超过未连边粒子的最近距离，平铺的布也会被自己推开。
cl-s5-title = 5 · 读回状态
cl-s5-p1 = 粒子用一次批量调用读回：位置是世界坐标，另一个通道是逆质量，逆质量为 0 就表示该粒子被钉住。返回值是粒子总数而不是实际写入的条数，所以缓冲区要按总数分配。
cl-s5-p2 = 先用空指针和容量 0 调一次拿到总数，再分配内存。每个位置 24 字节，即三个双精度；每个逆质量 8 字节。
cl-s5-p3 = 其余读取都是可选的：softBodyReadTriangles 与 softBodyReadNormals 给出壳体的面与法线，softBodyReadStress 给出每条边的应变，softBodyGetParticle 单独读一个粒子。它们都只读，不改变状态。
cl-s6-title = 6 · 完整场景：风中旗
cl-s6-p1 = 下面的程序就是完整场景：十二乘十的旗面，顶部两角钉住，XPBD 结构边与对角弯曲边，自碰撞，风，四秒步进，最后读回锚点和自由角。
cl-s6-p2 = 它沿用配方页里的 MPSNative 声明，并从第一个参数加载动态库。
cl-s6-p3 = 要改成挂在杆上的旗，只需把第一列的每个粒子都钉住：col 为 0 时传 pinned 1，其余构建不变。
jl-tag = // tutorial · soft bodies
jl-title = 果冻、气球与 XPBD 开关
jl-desc = 一个四面体网格的果冻方块和一个靠气压鼓起来的气球：静止体积与守住它的约束、各向异性、两个物体之间的内聚，以及那个决定它们是否形变的求解器开关。
jl-intro = 本章按果冻和气球的搭建顺序走一遍软体的 C ABI 入口和对应的 Java 名字：四面体网格、它保持的体积、把闭合壳鼓起来的气压、随方向变化的刚度、两个物体之间的内聚，最后是决定距离约束和四面体约束到底有没有被求解的那个开关。C 名字全部来自生成的头文件，Java 名字全部是 MPSNative 已发布的方法。
jl-s1-title = 1. 一次调用建出四面体网格
jl-s1-p1 = softBodyBuildTetraMesh 接收粒子位置、按四个索引一组铺平的四面体、每个粒子的质量、一个 compliance 和迭代次数，返回物体 id，它是从 0 开始的稠密索引，-1 表示调用被拒绝。它把每个粒子都建成动态粒子，为每个四面体缓存带符号的静止体积，把每个四面体的六条边加成 XPBD 距离约束（共享边去重），然后把物体切到 XPBD。下面的片段沿用教程章节已经打开的世界和受限 arena。
jl-s1-p2 = 四个索引还不等于一个四面体：它们必须指向四个互不相同、且不共面的点，因为静止体积取的就是调用那一刻这四个位置的带符号体积，压平的那个会缓存成 0，体积约束也就没有东西可守。填满一个盒子的常用办法是 Kuhn 剖分，每个格子六个四面体，全部共用格子的 0-7 对角线；每轴 n 个粒子的格子阵列有 n 的三次方个粒子、n 减一的三次方个格子，四面体数是格子的六倍。
jl-s1-p3 = 读取之前有两道上限：最多 1000000 个粒子、最多 4000000 个四面体索引。超过任一道上限返回 ERR_CAPACITY，也就是错误码 4；粒子数为 0、质量非正或非有限、compliance 为负或非有限、迭代次数为 0、或同一个四面体里出现重复索引，返回 ERR_INVALID_ARGUMENT，也就是错误码 2。这个调用不加三角形，所以结果有体积没有表皮，这正是果冻而不是气球的地方。
jl-s2-title = 2. 静止体积和守住它的约束
jl-s2-p1 = softBodyAddTetrahedron 是批量构建的增量版本：它往已存在的物体上追加一个四面体，并缓存这四个当前位置的带符号体积。网格由多块拼起来、或者物体是一个粒子一个粒子搭出来时用它；它不加边，所以距离约束由调用方自己负责。
jl-s2-p2 = softBodySetVolumeConservation 让体积约束有自己的一份 compliance，按 compliance 除以 dt 的平方求解，因此与距离求解器无关。compliance 取 0 是刚性、不可压缩：边可以很软，整块仍然保持构建时的体积。清掉它就把四面体交还给求解器的全局 compliance；气压与这两者都正交，因为气压是向外的力，而这里是约束。
jl-s2-p3 = softBodyTotalVolume 是读的一侧：它对每个四面体把当前体积的绝对值除以静止体积的绝对值再求和，所以静止的物体报出的就是四面体个数，被压扁的物体报得更小。softBodyReadTetrahedra 返回这个个数，也能把索引组拷出来交给渲染层。物体回到的是它被构建时的形状，所以要用它该保持的形状去构建。
jl-s3-title = 3. 闭合壳上的气压
jl-s3-p1 = 气球的搭法相反。softBodyCreate 建一个空物体，softBodyAddParticle 加入八面体的七个点，softBodyAddTriangle 把它的八个面加成表皮；每次三角形调用还会把三条边登记为距离约束，所以表皮本身就有结构。
jl-s3-p2 = 距离约束和四面体都属于 XPBD 的工作，所以 softBodyConfigureSolver 要放在它们之前：模式 1、迭代次数大于 0、compliance 有限且不小于 0。softBodyCreate 直接建出来的物体在 MassSpring 模型里，而模式 0 就是那个模型，不是 XPBD 的变体。
jl-s3-p3 = softBodySetPressure 是里面的空气。每一步它沿面法线把每个自由粒子向外推，力等于气压乘以面积，所以数值的单位是力每面积；大于 0 即启用，等于或小于 0 即关闭，softBodyClearPressure 则把它移除。要读成一个气球，表皮必须是闭合的：闭合流形围住体积、均匀鼓起，开口的薄片只会沿它那一侧的面法线鼓，而完全没有三角形的四面体网格连表面碰撞体都没有。
jl-s4-title = 4. 方向刚度和两个物体之间的黏合
jl-s4-p1 = softBodySetAnisotropy 让刚度随方向变化：在 enabled 非零、三个轴有限且不为负时，每条边的有效 compliance 变成基础 compliance 除以 x 乘 nx 平方加 y 乘 ny 平方加 z 乘 nz 平方，其中 n 是这条边的单位方向。某个轴大于 1 就让它方向上的边更硬，取 4、1、1 得到的果冻侧向容易折、沿 x 方向抗。enabled 取 0 或三个轴都为 0 就恢复各向同性，分量为负或非有限则被拒绝。
jl-s4-p2 = softBodySetCohesion 是物体之间的黏合，不是物体内部的：两个都启用了它的物体，各自的自由粒子一旦互相接近到 radius 以内，就会被拉到这个接触距离上。被拉到超过 break_distance 的配对会撕开、不再相吸，break_distance 取正无穷是允许的，表示永久黏合；break_distance 不大于 radius 会被拒绝，radius 非正和 stiffness 为负同样被拒绝。
jl-s4-p3 = 黏合从任意一侧都能解除：对一个物体调用 softBodyClearCohesion 就够了，因为一条黏合需要两边都启用。阻尼是另一个旋钮，既不碰刚度也不碰静止长度：softBodySetDamping 每一步把每个自由粒子的速度乘以 1 减 d，所以 0 到 1 开区间内的值让抖动更快停下，取 0 则一直振。
jl-s5-title = 5. XPBD 开关，以及与布料的区别
jl-s5-p1 = 一个物体只带一个求解器。softBodyConfigureSolver 的模式 0 选的是胡克弹簧模型、用半隐式欧拉推进，模式 1 选的是 XPBD，带一个迭代次数和一个 compliance，并且只有模式 1 才求解距离约束和四面体约束。批量构建器已经替你切到 XPBD，softBodyCreate 没有，而这个开关随时可以再调。
jl-s5-p2 = 求解属于世界。worldStep 推进世界里的每个软体，而按物体步进的 softBodyStepMassSpring 和 softBodyStepImplicit 是为了 ABI 稳定而发布的保留入口：它们校验完参数后返回 ERR_UNSUPPORTED，也就是错误码 5，而不会真的让物体动起来。一帧就是一次 worldStep，与物体数量无关。
jl-s5-p3 = 布料是同一套机制换了个平面拓扑。softClothCreate 在两个轴张成的平面里建一张矩形网格，用一份 stiffness 和一份 damping 填出结构、剪切、弯曲三族弹簧；它没有四面体也不围体积，所以气压和体积守恒都无从下手。下表是同一套 ABI 在两边的样子。
jl-s5-t-h1 = 体软体（本章）
jl-s5-t-h2 = 布料（softClothCreate）
jl-s5-t-r1c1 = 粒子、边和四面体；每个格子缓存一份静止体积。
jl-s5-t-r1c2 = 粒子加弹簧的矩形网格；没有格子。
jl-s5-t-r2c1 = 围住体积，所以体积守恒和气压都适用。
jl-s5-t-r2c2 = 开放表面，不围体积，两者都不适用。
jl-s5-t-r3c1 = 闭合三角形壳给它表面碰撞体；只有四面体网格则没有。
jl-s5-t-r3c2 = 薄片本身就是表面，边界可以由 pin 模式固定住。
jl-s5-t-r4c1 = softBodyBuildTetraMesh，或者 softBodyCreate 配粒子、三角形和四面体。
jl-s5-t-r4c2 = 一次 softClothCreate，之后用那些 softBody 入口做风、撕裂和读回。
jl-s6-title = 6. 完整场景
jl-s6-p1 = 下面的程序把整件事拼起来：一个固定的半空间地面、贴着地面落下并启用了代理碰撞的果冻方块、方块上方的气球、两个物体上的黏合，以及 60 Hz 下 240 步的循环。每个 id 都在产生它的那次调用处检查，所以被拒绝的入口会停在它自己的名字旁边，而不是稍后变成一个安静的 0。
jl-s6-p2 = 循环结束后的两个总量就是上面几节说的同一个测量：果冻保持体积时报出四面体个数，被压扁时报得更小；气球在被气压撑开时报告的值大于它的个数。循环里没有做的是按物体步进，因为没有这样的入口可调。
jl-s6-p3 = 这个场景也正是各个入口不再彼此独立的地方。网格定下静止体积，体积约束守住它，气压把闭合壳鼓起来，轴让刚度带方向，黏合把两个物体连在一起，而求解器开关决定这一切到底有没有被求解。
mo-tag = // 教程 · 地月转移
mo-title = 地月转移：一次拼接圆锥飞行
mo-desc = 一次完整的 mps-cosmos 地月转移：地球以点源提供引力场，月球作为会移动的引力源插入，用霍曼预算确定地月转移注入，滑行约四天，再从状态与快照入口读回最近距离，并与公式层对照。
mo-intro = 本章让一颗探测器从 622 km 近地圆轨道飞向月球，并让每个数字都可追溯：在建立世界之前先用三个公式入口算出转移预算，用一条 arena 命令完成注入，滑行在到月球的径向速度变号处结束，最后由读回结果决定是飞掠还是捕获。最后一节是完整程序。
mo-s1-title = 1. 解析预算
mo-s1-p1 = 预算是三个公式入口，这里用 Rust 调用，因为它们就住在这个 crate 里：hohmann_transfer 调两次，一次目标为月球半长轴，一次目标为短 10 000 km 的瞄准半径；kepler_period 给出月球周期；hill_sphere_radius 给出月球引力占优的范围。两个霍曼解只差目标半径：第一个是公布的预算，第二个是程序实际飞行的解，而瞄准半径让探测器得到一条碰撞参数，而不是撞上月球。
mo-s1-p2 = 取 r1 = 7.0e6 m、r2 = 3.844e8 m、mu = 3.986004415e14 m^3/s^2、e = 0.0549，得到：圆轨道速度 7 546.05 m/s，标称注入 3 029.82 m/s，实际注入 3 027.29 m/s，到目标半径时的到达速度 197.69 m/s，转移时间 414 387.9 s，即 4.796 d，月球周期 2 371 843.6 s，即 27.452 d，出发相位角 117.104 度，相对月球的到达速度 820.62 m/s，Hill 半径 5.8146e7 m。这些都是解析值。
mo-s1-p3 = 交点部分是在这些数字上做的二体预测：取碰撞参数 b = 1.0e7 m、v_inf = 820.62 m/s，月球双曲线的偏心率为 sqrt(1 + (b v_inf^2 / mu_moon)^2) = 1.69899，半长轴为负的 mu_moon / v_inf^2 = -7.28052e6 m，近月点在月心 5 089 km 处，即高度 3 352 km，该处速度 1 612.52 m/s，圆轨道速度 981.53 m/s，捕获需要 630.99 m/s。这些是解析预测，不是测量值。
mo-s1-p4 = 积分器实际读取的引力场并不精确等于 mu / r^2：在地球半径两倍以内使用地球条目的椭球形式，在 10R 到 100R 的壳层里无论请求几阶都会加上表中的带谐项，所以实际弧线与二体椭圆有差别。在月球距离处这一差别远小于 10 000 km 的瞄准量，剩下的部分由读回测量。
mo-s2-title = 2. 世界：地球引力场与作为源的月球
mo-s2-p1 = C 宿主无法同时包含两个已发布的头文件：rigid_body.h 与 cosmos.h 各自定义 struct Bool，而只有 struct Vec3 带包含守卫，所以下面的程序只包含 cosmos.h。公式层仍可通过三个 cosmos 包装入口到达：cosmos_hohmann_departure_velocity 内部运行 hohmann_transfer，并把它给出的速度沿原方向加上 delta_v1；cosmos_mean_motion 返回 n = sqrt(gm / a^3)，也就是 kepler_period 反解成周期的那条开普勒定律；cosmos_hill_radius_for 调用 hill_sphere_radius。第一段代码就是这三次调用，其中每个数字都必须与上面的 Rust 段相等。
mo-s2-p2 = 这几行打印的预算与 Rust 段相同：圆轨道速度 7 546.05 m/s，实际注入 3 027.29 m/s，返回的转移速度沿 +y 为 10 573.35 m/s，半个转移周期 414 387.9 s，出发相位 117.104 度。速度向量原样保存，也原样写入命令环，所以算术与物理不可能互相矛盾。
mo-s2-p3 = 舞台是四条调用：set_central_body 指定地球，供诊断与 Hill 半径使用；add_celestial 以 0 阶注册地球引力场；两次插入分别放置探测器与月球。探测器先插入，因为命令环按 arena 索引寻址天体，而 arena 索引就是插入顺序。月球用 insert_body_as_gravity_source 插入，而不是 add_moon：add_moon 把 MOONS[0] 注册为锚定在世界原点的天体源，且没有任何 cosmos 入口能移动天体源，于是探测器会在地心感受到月球的 GM。
mo-s2-p4 = 月球从 117.104 度出发，距地心 3.844e8 m，速度为圆轨道速度 sqrt(3.986004415e14 / 3.844e8) = 1 018.30 m/s；这里地球是固定支点，所以这是只含地球的速度，而不是常见的质心系 1.022 km/s。对同一个天体，cosmos_hill_radius_for 返回 5.8146e7 m，与 Rust 段用 hill_sphere_radius 得到的数字相同，因为两者都把中心天体的 GM 除以 G，并取该天体自身的质量。
mo-s2-note = 0 阶表示不做球谐展开，但该入口在 10R 到 100R 的壳层里仍会加上表中的 J2 到 J6 带谐项：在地球半径 60 倍处，J2 项为 1.5 J2 (R / r)^2 = 4.5e-7 的地心引力，远低于读回能分辨的量级。
mo-s3-title = 3. 地月转移注入
mo-s3-p1 = 注入是共享 arena 里的一条命令：先建 arena，在 flags 的第 16 到 32 位声明命令协议版本 3，再用 CommandType 2 SetVelocity 写入绝对速度。排空发生时探测器仍在 7.0e6 m 处、仍是插入时的速度，所以公式层返回的那个向量就是全部点火量，不需要猜方向。没有握手时每条命令都会被拒，计数器上升，探测器会以近地轨道速度飞走。
mo-s3-p2 = 写入命令环的向量是沿 +y 的 10 573.35 m/s，也就是 7 546.05 m/s 的圆轨道速度加上 3 027.29 m/s 的 delta_v1，且这一步之后被拒命令计数仍必须是 0。按 320 s 比冲的齐奥尔科夫斯基公式：质量比 exp(3 027.29 / (320 * 9.80665)) = 2.6240，也就是 1 000 kg 进入转移时只剩 381.1 kg；同一个方程以 space_tsiolkovsky_delta_v 发布。两个数都是解析值。
mo-s3-p3 = SetVelocity 之所以在这里精确，只因为出发点是已知的。在轨道任意一点点火要用 CommandType 4 ApplyImpulse，冲量以 N s 计，等于质量乘以沿速度方向的 delta-v，机动一章用的就是那种写法。
mo-s4-title = 4. 滑行到近月点
mo-s4-p1 = 滑行只需要一个几何判据，而不是计时器：步进、读取两边状态、组成相对位置与相对速度，并在月球 Hill 球内第一次出现径向速度 r_rel dot v_rel 由负变正的那一步停下。那就是月球交会的近月点，且不要求相位角完全准确。
mo-s4-p2 = 解析飞行时间对应 41 439 步、每步 10 s，每步要做四次 ABI 读取：两个天体的位置与速度。在 1 612.52 m/s 的近月点速度下，10 s 一步会让探测器走过 16 km，所以报出的最近距离精度在几十公里量级。大于 10 s 的步长会被以 -4 跳过，所以这里正好取上限。
mo-s4-p3 = 如果循环跑完 60 000 步仍没有近月点，程序会明说，而不是为一次没发生的交会打印捕获预算。Hill 球这道门很重要：在该球之外出现的径向速度变号与月球无关，那里的运动仍由探测器的地心弧线决定，月球只是一个远处的源。
mo-s5-title = 5. 状态与快照：飞掠还是捕获
mo-s5-p1 = 这里同时给出两条读回路径，便于互相核对：cosmos_body_translation_out 与 cosmos_body_linvel_out 读单个天体，cosmos_world_dynamic_body_snapshot 一次读回全部。探测器所在的行用打包句柄匹配得到，绝不假设插入顺序，因为删除一个天体后，下一次插入会复用它留下的槽位。
mo-s5-p2 = 快照为每个动力学刚体写 7 个 f64：先是位置 x y z，再是四元数 i j k w，而 handles[i] 与 insert_body 返回的打包句柄相同，所以匹配是精确的。匹配到的行必须与状态入口一致；若不一致，错的是行查找，而不是物理。
mo-s5-p3 = 捕获用的还是预算里的活力公式，只是代入了测得的近月点：该处的圆轨道速度是 sqrt(mu_moon / r_min)，而 a = 1 / (2 / r_min - v_rel^2 / mu_moon) 说明这次到达是束缚的还是双曲线的。圆化所需的点火是 v_rel - sqrt(mu_moon / r_min)；二体预测在 5 089 km 处为 1 612.52 - 981.53 = 630.99 m/s，程序打印的数值则把预测换成了测量。
mo-s5-p4 = 不要把预算里的 delta_v2 当成捕获点火：825.71 m/s 是在月球距离上绕地球圆化，没有探测器会这样做。但它仍有用：对标的霍曼解来说，它恰好也等于相对月球的到达速度，也就是月球双曲线起算的 v_inf。
mo-s6-title = 6. 完整转移
mo-s6-p1 = 完整程序就是把五个片段按顺序连起来，包含头文件与常量放在最前面：预算、建世界、注入、滑行、读回。它只包含 cosmos.h，所以公式层不需要第二个头文件；它在成功路径上销毁世界，并在第一个失败的检查处返回 1。
mo-s6-p2 = 值得做两个实验：把 AIM 改成 2.0e7 m，近月点会升高，捕获点火会变小；或者保持 AIM 而把出发相位挪 90 度，月球就离到达点四分之一圈远，循环会报告没有近月点。预算是解析的、不会动；动的只有测量值。
sc-tag = 实战教程 · 场景
sc-title = 烘焙静态场景
sc-desc = 用批量接口把成百上千个静态方块和斜坡合成一个 compound，再用射线查询，并让一个动态刚体在其上运动。
sc-intro = 烘焙场景就是一串 ColliderRequest 加一次调用：批量接口按材质键分组，把无父刚体的请求合并成一个 compound，再用一次 ColliderSet 插入整片场景，于是广相后来看到的是一项而不是几百项。
sc-s1-title = 场景就是一个请求数组
sc-s1-lead = 每个静态方块或斜坡就是一条请求：一个形状描述、一个位姿，以及决定谁能并入同一个 compound 的材质字段。
sc-s1-note = world_merge_static_shapes 的参数与 world_batch_add_colliders 相同，但只要有一个请求的 body_parent 非零，就整批以 ERR_INVALID_ARGUMENT 拒绝。
sc-s2-title = 合并键决定碰撞体数量
sc-s2-lead = 请求按由十二个字段构成的键分组；每个静态组变成一个 compound 和一个句柄，所以句柄数等于不同键的数量，而不是方块的数量。
sc-col-field = 键字段
sc-col-effect = 为什么会拆开场景
sc-row-mat = 摩擦、恢复系数、密度、侵蚀余量
sc-row-mat-why = 一个 compound 只有一种材质，所以摩擦 0.9 与 0.6 的部件会落在两个碰撞体里。
sc-row-groups = 碰撞组、求解组
sc-row-groups-why = 两套掩码对都在键里，所以掩码不同的部件即使看起来一样也不会共用 compound。
sc-row-events = 活动事件、活动钩子
sc-row-events-why = 事件属于 compound，所以不可能只有某个部件报告接触而邻居静默。
sc-row-sensor = 传感器标志
sc-row-sensor-why = 传感器部件会从同材质的实体部件中拆出去。
sc-row-parent = 父刚体
sc-row-parent-why = 父刚体非零的请求不参与合并，每条产生一个句柄，而 merge_static_shapes 会直接拒绝这种数组。
sc-s2-pose = 形状和位姿不在键里：材质相同的地砖和倾斜斜坡会进入同一个 compound，各自在其中保留自己的位姿。
sc-s2-groups = 碰撞组由 memberships 掩码和 filter 掩码组成，ABI 用 AND 测试构造这对掩码，所以只有双方的 memberships 各自命中对方的 filter 时两个碰撞体才交互。
sc-s2-solver = 求解器对求解掩码使用同样的成对测试，所以空的求解掩码会让接触根本不生成，而不只是没有冲量。
sc-s2-events = active_events 是键字段，所以整个 compound 要么都报告事件要么全都静默；批量接口没有阈值字段，插入后要对每个返回的句柄设置阈值。
sc-s3-title = 预设填补空缺，侵蚀改变形状
sc-s3-lead = 预设提供请求留在零上的值：摩擦、恢复系数、密度和侵蚀余量在请求值小于等于零时都会被替换。
sc-col-preset = 预设
sc-col-friction = 摩擦
sc-col-rest = 恢复系数
sc-col-erosion = 侵蚀余量
sc-s3-erosion = 非零侵蚀余量会把长方体、圆柱或圆锥重建为圆角变体，所以烘焙出的地砖是圆角长方体，顶面比作者给定的半高再高出一个余量。
sc-s3-zero = 全零预设会关闭所有替换，这是请求唯一能表达真正 0.0 摩擦或 0.0 恢复系数的方式。
sc-s3-fields = 预设里还带线性阻尼、角阻尼、CCD 子步和求解迭代数，但合并路径只读取上面四个填充值，所以这四个值不会作用到碰撞体上。
sc-s4-title = 代价与保留
sc-s4-lead = 合并既不免费也不无损：代价体现在插入时、内存里，以及你再也无法单独寻址的东西上。
sc-limit-requests = MAX_BATCH_REQUESTS 为 100000；更大的数量会在读取第一个请求之前就被 ERR_CAPACITY 拒绝。
sc-limit-compound = MAX_COMPOUND_PARTS 为 50000；超过它的合并组会写入 ERR_CAPACITY，并丢弃超出上限的部件，于是场景会比你发送的数组更短。
sc-limit-buffer = 输出缓冲区至少要能放 count 个句柄，因为一条请求最多产生一个句柄；镜像测试记录到两条请求只留一个位置时返回 0 并写入 ERR_CAPACITY，碰撞体集合大小仍为 0。
sc-limit-partial = 缓冲区检查与形状检查都是全有或全无，而 compound 上限是部分生效，所以每次烘焙后都要把返回数量和请求数量对比。
sc-s4-keep-title = 合并保留的东西
sc-keep-1 = 每个部件保留精确形状（包括圆角变体），并以 compound 内局部部件的形式保留自己的位姿。
sc-keep-2 = compound 携带其键上的摩擦、恢复系数、组掩码和事件位，所以过滤与事件行为与设定完全一致。
sc-keep-3 = 整个组只占一项广相条目和一个包围体，这正是烘焙的全部意义。
sc-keep-4 = 一个句柄代表所有部件，所以射线或点查询返回它时就表示命中了整片场景。
sc-s4-lose-title = 合并失去的东西
sc-lose-1 = 逐部件句柄：单块地砖再也无法单独移动、替换或删除。
sc-lose-2 = 逐部件报告：接触事件只给出 compound，而不是被碰到的那块地砖。
sc-lose-3 = compound 以无父刚体的方式插入，之后无法再挂到刚体上，这类形状的密度也会被忽略。
sc-lose-4 = 分组按位精确相等，所以某条请求多出一个掩码位就会多花一个碰撞体。
sc-s5-title = 陷阱：全零的请求不与任何东西碰撞
sc-s5-lead = 全零初始化的 ColliderRequest 把两套组掩码都留在零，ABI 原样拷贝，而两个空掩码的 AND 测试永不成立，于是每个烘焙部件都被插入、被计数，却完全不参与交互。
sc-s5-solver = 求解器成对测试在同一对掩码上失败，窄相根本不会生成接触；不会报错，步进仍报告成功。
sc-s5-measured = 镜像测试的辅助函数把两套掩码都留在零，步进测试只断言步进不失败，所以一次烘焙在句柄数和部件数上看起来正确，却从不发生任何接触。
sc-s5-fix = 在烘焙前给每条请求设置两套掩码；片段末尾那两行赋值就是全部修复。
sc-s6-title = 完整的烘焙与运行
sc-s6-lead = 一个程序：把 400 块地砖和两条斜坡烘焙成一个 compound，用射线找到它，再通过同一个批量接口挂上运动体，然后步进四秒。
sc-s6-out = 第一行输出是确定的：侵蚀余量给 0.5 的半高再加 0.01，射线停在 y = 0.510，compound 报告 402 个部件。
vc-tag = // 教程 · 火山
vc-title = 火山喷发：地形、火山弹与熔融
vc-desc = 刚体接口上的一个完整小场景：搭一块高度图地形，注册带喷口、羽流与喷发率的火山源，让羽流阻力、火山弹与热暴露作用于三个动力学刚体，读出温度与熔融阈值，并在收尾时不让已熔融的刚体复活。
vc-intro = 本章搭一个场景，从第一帧一直跑到收尾。它只使用已发布的入口：rigid_body.h 里的 C 名字，以及为它们生成的 JNI 方法，参数顺序完全一致。下文引用的常量都来自火山模块；场景数值则是本页自己选的。
vc-s1-title = 1. 地形场景
vc-s1-p1 = 场景从竖直向下的 9.81 m/s^2 重力开始，地面是一块高度图碰撞体。构建器读取 data_x 乘 data_y 个高度值和一个缩放向量；高度场以原点为中心，缩放 x 与 z 定出范围，缩放 y 乘到每个高度上。没有父刚体的碰撞体是静态的，所以地形永远不动。
vc-s1-p2 = 这张网格是五乘五，中间是一个浅火山口：外圈 4 m、中间一圈 2 m、内圈 1 m、喷口处 0 m。200 m 的范围给出四个 50 m 的格子。三个动力学球体落在火山口底部上方，每个球体带一个半径 0.8 m、密度 2700 kg/m^3 的球形碰撞体；这份碰撞体质量就是之后熔融流程缩放用的基准。
vc-s2-title = 2. 火山源
vc-s2-p1 = volcano_add 注册一个源，并把稳定的 id 写进 out_id。喷口是竖直柱体的底部；同一组参数既决定羽流速度场，也决定任意点的热暴露。
vc-s2-p2 = 调用在保存任何状态之前校验每个参数：喷口必须有限，plume_radius 与 plume_height 必须有限且为正，max_updraft 必须有限且非负，lava_temperature 必须有限，ejecta_rate 必须有限且非负。坏值返回 ERR_INVALID_ARGUMENT，空世界返回 ERR_NULL_POINTER，源数量已达上限的世界返回 ERR_CAPACITY。
vc-s2-t-h1 = 参数
vc-s2-t-h2 = 含义与约束
vc-s2-t-r1c1 = vent
vc-s2-t-r1c2 = 喷口位置，单位米；羽流轴是经过 vent.x 与 vent.z 的竖直线，喷口以下的点按零高度处理。
vc-s2-t-r2c1 = plume_radius
vc-s2-t-r2c2 = 柱体底部半径，单位米，必须为正。柱体随归一化高度线性变宽，所以在 q 处的半径是 plume_radius 乘上 1 加 2q。
vc-s2-t-r3c1 = plume_height
vc-s2-t-r3c2 = 柱体高度 H，单位米，必须为正。归一化高度 q 等于 h 除以 H。
vc-s2-t-r4c1 = max_updraft
vc-s2-t-r4c2 = 喷口处的核心竖直速度，单位 m/s，必须非负。取零是真正的熔岩湖：没有风，但热暴露照旧。
vc-s2-t-r5c1 = lava_temperature
vc-s2-t-r5c2 = 喷出物温度，单位 K；取 0 选择玄武岩默认值 1473.15 K。环境空气是 293.15 K。
vc-s2-t-r6c1 = ejecta_rate
vc-s2-t-r6c2 = 近喷口区内每秒的火山弹数量；取 0 关闭喷出。火山弹只到达水平距离不超过 plume_radius、喷口以上高度不超过 plume_height 一半的点。
vc-s2-p3 = 本页注册 200 m、2000 m、60 m/s、玄武岩默认温度和每秒三颗，除喷发率外正是羽流默认值。这个 id 就是源唯一的句柄，留给 volcano_remove 使用。
vc-s3-title = 3. 读取场
vc-s3-p1 = volcano_advance 按 dt 推进每个源的时钟；每帧在 volcano_apply 之前调用一次，喷出流就只前进一次。采样是只读的：volcano_sample_flow 把所有源的流速求和写入一个 Vec3，volcano_sample_temperature 报告所有源里最高的暴露温度，且不会低于环境温度。
vc-s3-p2 = 流场是一个高斯柱体。半径是 plume_radius 乘上 1 加 2q，核心因子是负的 r 平方除以半径平方的指数，上升速度在 q 等于 1.2 处线性衰减到零。一个围绕 q 等于 1 的高斯形蘑菇盖径向出流，尺度为 max_updraft 的 0.4 倍。温度复用同一个核心因子和同一个线性衰减，从喷口处的 lava_temperature 插值到顶部的环境温度。
vc-s3-p3 = volcano_body_temperature 读取某个刚体被跟踪的温度，在热状态存在之前返回 ERR_NOT_FOUND (3)。volcano_set_body_temperature 直接写这个状态，不存在时创建它，这就是脚本预热路径。
vc-s4-title = 4. 熔融流程
vc-s4-p1 = volcano_apply 是唯一会改动刚体的调用。它遍历每个动力学且启用的刚体，在刚体原点采样羽流，施加羽流阻力，在近喷口区加入火山弹动量，然后让刚体温度朝暴露温度移动。
vc-s4-p2 = 温度步进是显式的：新温度等于旧温度加上 heat_exchange_rate 乘暴露温度与刚体温度之差再乘 dt。温度高于 melt_point 后，刚体每秒失去剩余质量的比例等于 melt_rate 乘超热除以熔点的值，所以 melt_rate 就是两倍熔点处的每秒损失比例。剩余质量比例积分这个损失，并在零处截断。调用会以 ERR_INVALID_ARGUMENT 拒绝非有限或负的 dt、非有限或非正的 melt_point，以及负的 melt_rate 或 heat_exchange_rate；dt 等于零会被接受，但不产生任何作用。
vc-s4-p3 = 熔融会缩放刚体的附加质量槽：模块把总质量目标设为 mass_scale 乘首次接触时记录的原始总质量，再从目标里减去碰撞体那部分，所以附着的碰撞体质量保持不变。mass_scale 小于等于 0.05 时刚体完全熔融：它被就地禁用，打包句柄在容量允许时写进 out_melted。两个计数器都只报告本次调用；更早的帧里已经熔融的刚体不会再次上报。
vc-s4-note = 原始质量是延迟记录的。刚插入的刚体在第一次步进刷新质量属性之前可能报告零质量，所以基准落在第一次看到非零质量的 apply 上；始终报告不出质量的刚体永远不会熔融。wake_up 传 1 才会包含睡眠中的刚体，传 0 会完全跳过它们。
vc-s5-title = 5. 清场但不复活
vc-s5-p1 = volcano_remove 只删除一个源，保留每个刚体的温度与质量比例，所以再次注册的源会从场停下的地方继续。volcano_clear 删除所有源和整张逐刚体热表。
vc-s5-p2 = 两个调用都不会重新启用已熔融的刚体。这样的刚体是在原地被禁用的，总质量最多只剩原始总质量的百分之五；volcano_clear 之后它的热表项没了，所以 volcano_body_temperature 返回 ERR_NOT_FOUND，新注册的源也热不到它，因为 volcano_apply 仍然跳过禁用的刚体。不要重新启用这些句柄：它们会带着熔融后的质量和环境温度回来，变成一个与场景不再相符的刚体。
vc-s5-p3 = JNI 表面与 C 入口一一对应，volcano 前缀保持不变，其余部分改成驼峰。生成类是 RapierNative，位于 org.polaris2023.mps.rapier 包。
vc-s5-t-h1 = C 入口
vc-s5-t-h2 = JNI 方法
vc-s5-t-r1c1 = volcano_add
vc-s5-t-r1c2 = volcanoAdd
vc-s5-t-r2c1 = volcano_remove
vc-s5-t-r2c2 = volcanoRemove
vc-s5-t-r3c1 = volcano_clear
vc-s5-t-r3c2 = volcanoClear
vc-s5-t-r4c1 = volcano_advance
vc-s5-t-r4c2 = volcanoAdvance
vc-s5-t-r5c1 = volcano_sample_flow
vc-s5-t-r5c2 = volcanoSampleFlow
vc-s5-t-r6c1 = volcano_sample_temperature
vc-s5-t-r6c2 = volcanoSampleTemperature
vc-s5-t-r7c1 = volcano_body_temperature
vc-s5-t-r7c2 = volcanoBodyTemperature
vc-s5-t-r8c1 = volcano_set_body_temperature
vc-s5-t-r8c2 = volcanoSetBodyTemperature
vc-s5-t-r9c1 = volcano_apply
vc-s5-t-r9c2 = volcanoApply
vc-s6-title = 6. 完整喷发场景
vc-s6-p1 = 下面的程序把整个场景放在一处：地形、三个刚体、一个源、十秒喷发、熔融读回与收尾。它链接生成的 RapierNative 类，并把本地库路径作为第一个参数。
wx-tag = 实战教程 · 天气
wx-title = 天气沙盒：台风、龙卷与冰雹同场
wx-desc = 一个小镇场景同时挂着三个灾害源：注册台风、龙卷与冰雹单元，逐步推进世界，读回每步的计数与刚体状态。
wx-intro = 本章沿着 C 头的灾害入口和它们在 RapierNative 上的 Java 名字走：把海上的台风、广场上的龙卷和广场上空的冰雹单元注册进同一个世界，再用 disasterAdvance、disasterApplyForces 和 worldStep 跑完整帧。每次调用写出的两个计数说明多少刚体吃到风、多少个冰雹冲量落地，平移与线速度把刚体读回。风廓线、冰雹终端速度和播种都来自 mps-formula 的公式，不是可以随手调的数。
wx-s1-title = 1. 小镇场景与三个来源
wx-s1-p1 = 场景是一块 400 米的刚性地面、广场上 24 个动态木箱，以及第一步之前注册的三个灾害源：东侧 30 公里处的台风、竖直轴穿过广场的龙卷、悬在广场上方半径 150 米的冰雹盘。disasterAddTyphoon、disasterAddTornado 和 disasterAddHail 各自返回状态码，并把稳定的源 id 写进 out 槽；这个 id 就是之后 disasterRemove 的入参，disasterClear 则一次清空所有源。
wx-s1-p2 = 0 表示取默认值而不是错误，但只对三个在文档里写明这一点的台风参数成立：inflow_fraction、height_exponent 和 reference_height 会回落到 0.15、0.11 和 10 米。其余参数都要校验：max_wind、radius_max_wind、core_radius、top_height、radius 和 hail_radius 只要不是正数就以 ERR_INVALID_ARGUMENT 拒绝，并且不写 id。
wx-s2-title = 2. 参数与它们的含义
wx-s2-p1 = 左列是 C 头使用的名字，Java 名只是大小写不同，所以 disasterAddTyphoon 依次接收 center、max_wind、radius_max_wind、translation、spin、inflow_fraction、height_exponent、reference_height、out_id。表中就是可调项的全集，风的形状本身由公式固定。
wx-s2-t-h1 = 参数
wx-s2-t-h2 = 含义
wx-s2-t-r1c1 = max_wind
wx-s2-t-r1c2 = 台风与龙卷：参考高度处的持续风速，单位 m/s。它定的是廓线的峰值，而不是地面处的值。
wx-s2-t-r2c1 = radius_max_wind
wx-s2-t-r2c2 = 台风：最大风半径 Rm，单位米。在它以内切向风随距离线性增长，在它以外按 Rm 除以 r 的 0.6 次幂衰减。
wx-s2-t-r3c1 = spin
wx-s2-t-r3c2 = 台风与龙卷：旋转方向。只保留符号，因此任何非零有限值都变成 +1 逆时针或 -1 顺时针，0 被拒绝。
wx-s2-t-r4c1 = inflow_fraction
wx-s2-t-r4c2 = 台风：切向风中指向眼壁的份额，也就是边界层辐合。允许 0 到 0.5，0 表示默认的 0.15。
wx-s2-t-r5c1 = height_exponent
wx-s2-t-r5c2 = 台风：高度幂律廓线的指数。允许 0 到 0.5，0 表示默认的 0.11。
wx-s2-t-r6c1 = reference_height
wx-s2-t-r6c2 = 台风：max_wind 所对应的参考高度，单位米。取 0 表示默认的 10 米，即标准测风高度。
wx-s2-t-r7c1 = core_radius
wx-s2-t-r7c2 = 龙卷：核心半径 Rc，单位米。切向风恰好在它上面达到峰值，在外侧按 Rc 除以 r 衰减。
wx-s2-t-r8c1 = top_height
wx-s2-t-r8c2 = 龙卷：漏斗相对基点的高度，单位米。在它以下涡旋保持全强度，风在这个高度的两倍处线性衰减到零。
wx-s2-t-r9c1 = updraft_fraction
wx-s2-t-r9c2 = 龙卷：上升气流峰值占 max_wind 的比例，被夹到 0 到 1。上升气流在漏斗中部、核心以内最强。
wx-s2-t-r10c1 = radius
wx-s2-t-r10c2 = 冰雹：单元的水平半径，单位米。刚体的水平距离不超过它就算在单元内，与高度无关。
wx-s2-t-r11c1 = intensity
wx-s2-t-r11c2 = 冰雹：每秒每平方米参考面积的期望撞击数。必须非负，取 0 时单元仍注册但不再产生撞击。
wx-s2-t-r12c1 = hail_radius
wx-s2-t-r12c2 = 冰雹：冰雹半径，单位米。按 917 kg/m3 的冰密度，它决定单颗质量，从而决定每次撞击的冲量。
wx-s2-p2 = 半径 1 厘米的冰雹约重 3.8 克，在固定的 0.47 阻力系数下终端速度约 20 m/s，因此单次撞击约带 0.078 牛·秒的冲量。这些数字由公式算出，不是上面参数里的取值。
wx-s3-title = 3. 推进、两个计数与刚体状态
wx-s3-p1 = 每帧顺序是固定的：先 advance，再 apply，最后 step。disasterAdvance 用平移速度乘 dt 移动两个风暴中心，并推进冰雹的随机数时钟；它接受 dt 为 0，拒绝负值。冰雹单元自身从不移动。
wx-s3-p2 = out_body_count 统计吃到非零风力的刚体数，即使两个涡旋同时推它也只算一次，而相对风速恰好为零的刚体不计入。out_impact_count 是本次调用新增的冰雹冲量个数，对所有刚体和所有单元求和。
wx-s3-p3 = 期望撞击数是 intensity 乘参考面积再乘 dt，在碰任何刚体之前就检查：超过 MPS_MAX_HAIL_IMPACTS 的 1,000,000 时，整次调用返回 ERR_CAPACITY，而不是去迭代一个由宿主决定规模的循环。计数本身在 u32 上限处饱和，不会回绕成一个小数。
wx-s3-p4 = 冰雹动量是以力的形式送入的：总冲量除以 dt 后走与风阻相同的力管线，所以由步进积分，并出现在刚体的力向量里。除非 wakeUp 非零，睡眠中的刚体会被跳过，同一个标志也会唤醒真正吃到力的刚体。
wx-s3-p5 = 两个计数都是每次调用的语义：要总数就自己累加，并且在 worldStep 之后读，让状态和计数描述同一帧。停在广场上的木箱照样会吃到风阻，因为力取决于相对风速，与接触无关。
wx-s4-title = 4. 先采样场，再相信这一步
wx-s4-p1 = 采样是只读的，而且力和它对每个刚体调用的就是同一组函数，所以它是检验布置的可靠方式。disasterSampleWind 把所有涡旋的切向风、入流和平移加在一起，冰雹对它没有贡献。
wx-s4-p2 = disasterSamplePressureDrop 累加的是气旋压差，即二分之一密度乘切向速度的平方。台风在任何距离都有贡献，因为廓线是衰减而不是截断的；龙卷在自身高度两倍以上返回零。与 disasterApplyForces 不同，这个入口不会把 0 密度换成默认值：必须显式传 1.225，否则得到的就是零压差。
wx-s4-p3 = 冰雹的随机流是确定性的，但不以风暴为键。注册时种子是注册表计数器乘 0x9E3779B9，之后每个刚体再加上自己句柄索引左移 32 位，由 splitmix64 同时驱动期望计数的随机取整和横向抖动。相同的世界状态与调用顺序逐位可重放，而换一个注册顺序就会换掉这条流。
wx-s5-title = 5. 完整的沙盒
wx-s5-p1 = 一个完整程序，从地面到最后一帧：搭小镇、注册三个源、采样风场、跑 600 步并打印两个计数以及 0 号木箱的高度和竖直速度，最后按注册时拿到的 id 移除三个源。
wx-s5-p2 = 把台风的 spin 由 +1 改成 -1 就得到南半球旋转，提高 intensity 让冰雹更密，或者移除龙卷看计数下降：刚体和帧顺序都不变，只有源在变。
nav-group-tutorials-hazards = 天气与灾害
nav-group-tutorials-soft = 软体实战
nav-tutorial-cloth = 布料与绳索
nav-tutorial-jelly = 体积软体
nav-tutorial-scene = 静态场景烘焙
nav-tutorial-weather = 天气灾害
nav-tutorial-volcano = 火山喷发
nav-tutorial-moon = 地月转移

ct-tag = 实战教程 · 城市
ct-title = 城市灾害：台风、龙卷与冰雹砸向一片街区
ct-desc = 六栋可断裂建筑、一个 DEM 瓦砾堆和三个灾害源组成的一个场景：先注册源，再逐帧推进、施加、步进，最后按断裂网格与刚体状态数出塌了几栋，并处理帧内消失的刚体。
ct-intro = 这一页把三样东西放进同一个世界：六栋用 Voronoi 种子预切好的断裂网格建筑、一个接收碎片的颗粒体，以及同时生效的台风、龙卷和冰雹。每个入口都是 rigid_body.h 里的 C 名字和它在生成的 RapierNative 上的 Java 名字，参数顺序一致；场景里的尺寸、阈值和材料是本页自己的选择，凡是从头文件或公式来的量都会在正文点明。
ct-s1-title = 1. 街区、瓦砾堆与六栋断裂网格
ct-s1-p1 = 场景是一块 400 米的刚性地面，顶面在 y 等于 0，地面之上是按三列两行排开的六栋建筑：x 取 -12、0、12，z 取 -6 和 6，尺寸都是 4 乘 8 乘 4 米，底面正好落在地面上。每栋都用 24 个 Voronoi 种子预切，创建入口返回的是稳定的断裂网格 id，不是刚体句柄，所以把它按 int 存，而不是当成 long 句柄。
ct-s1-p2 = 材料是五个 f64：杨氏模量 30 GPa、泊松比 0.2、断裂韧性 1e6、表面能 100、密度 400 千克每立方米。种子数上限是 1024，本页只放 24 个，排在 2 乘 4 乘 3 的格点上，edge_shrink 取 0.05 让相邻碎块一开始就留缝。每栋创建后立刻设模式 1 的应力阈值 2000 Pa，并把最大半长小于 2 米的碎块路由到颗粒体。
ct-s1-p3 = 颗粒体是一个 DEM 体：重力向量与世界一致，法向刚度 2e5、法向阻尼 40、摩擦 0.6、切向阻尼 0.2，后者必须在 0 到 1 之间。创建时的粒子半径只做校验、不被保存，每颗谷物的半径来自碎片路由的 grain_radius 和碰撞耦合的 particle_radius，所以三处都用 0.6 米。每颗谷物 2000 千克，24 颗约 48 吨，与 400 千克每立方米下 51 吨的楼体大致同量级；链接不会替你换算质量，这个值是宿主选的。
ct-s2-title = 2. 三个源与它们的参数
ct-s2-p1 = 下表左列是 C 头里的名字，Java 名只差大小写，所以 disasterAddTyphoon 依次接收 center、max_wind、radius_max_wind、translation、spin、inflow_fraction、height_exponent、reference_height、out_id。表中是三个源的全部可调项；风廓线和冰雹的物理量由 mps-formula 的公式固定，调不了。
ct-s2-h1 = 参数
ct-s2-h2 = 含义与约束
ct-s2-r1c1 = max_wind
ct-s2-r1c2 = 台风与龙卷：廓线的峰值风速，单位 m/s。必须有限且为正；对台风它是参考高度处的值，对龙卷它是核心边缘处的值。
ct-s2-r2c1 = radius_max_wind
ct-s2-r2c2 = 台风：最大风半径，单位米，必须为正。半径以内切向风随距离线性增长，半径以外按距离衰减。
ct-s2-r3c1 = spin
ct-s2-r3c2 = 台风与龙卷：旋转方向，只取符号，所以任何非零有限值都变成 +1 逆时针或 -1 顺时针，0 被拒绝。
ct-s2-r4c1 = core_radius
ct-s2-r4c2 = 龙卷：核心半径，单位米，必须为正。切向风在核心边缘达到峰值，外侧按半径比衰减。
ct-s2-r5c1 = top_height
ct-s2-r5c2 = 龙卷：漏斗相对基点的高度，单位米，必须为正。这个高度以下风保持全强度，再往上线性衰减，在两倍高度处归零。
ct-s2-r6c1 = updraft_fraction
ct-s2-r6c2 = 龙卷：上升气流峰值占 max_wind 的比例，被夹到 0 到 1。上升气流在核心以内、漏斗中段最强。
ct-s2-r7c1 = radius
ct-s2-r7c2 = 冰雹：单元的水平半径，单位米，必须为正。刚体只看水平距离是否不超过它，与高度无关。
ct-s2-r8c1 = intensity
ct-s2-r8c2 = 冰雹：每秒每平方米参考面积的期望撞击数，必须有限且非负。取 0 时单元仍然注册，但不产生撞击。
ct-s2-r9c1 = hail_radius
ct-s2-r9c2 = 冰雹：冰雹半径，单位米，必须为正。按 917 千克每立方米的冰密度，它决定单颗质量，从而决定每次撞击的冲量。
ct-s2-p2 = 三个台风参数允许用 0 取默认：inflow_fraction 回落 0.15、height_exponent 回落 0.11、reference_height 回落 10 米；其余参数各按自己的规则校验，0 不再有这层含义。校验在写 id 之前完成，所以被拒绝时 out 槽不动。成功时每次注册把稳定 id 写进槽里，这个 id 就是之后 disasterRemove 的入参。
ct-s3-title = 3. 每帧顺序：advance、apply、step
ct-s3-p1 = 顺序是固定的。disasterAdvance 先把每个风暴中心按平移速度乘 dt 移动，并推进冰雹的随机时钟；它接受 0 的 dt，拒绝负值。接着 disasterApplyForces 用更新后的中心算风阻和冰雹冲量，它只碰动力学刚体，除非 wakeUp 非零否则跳过睡眠体。最后 worldStep 积分，合法 dt 是大于 0 且不超过 1 秒的范围；用户力默认在步进结束时清空，所以每帧都要重新施加。
ct-s3-p2 = 断裂判定放在 advance 与 apply 之间：在每栋屋顶采样合成风，把 0.5 乘 1.225 乘风速平方的动压当作应力交给模式 1。阈值 2000 Pa 约对应 57 m/s；台风在街区处的切向风 45 m/s 只有约 1.2 kPa，而龙卷核心边缘的 80 m/s 约 3.9 kPa，所以让建筑断裂的是扫过街区的漏斗。setStress 一旦越线就在调用内完成替换，碎块和谷物因此在 apply 之前已经在世界里，同一帧就吃到风与冰雹。
ct-s3-p3 = 引擎不会把风速换算成断裂应力：模式 1 的应力值是宿主报上来的，这一页用动压当代理。另一条自动路径是撞击损伤，它在 world_step 里累加每对接触的总冲量，其中包含静止支撑的冲量，阈值压得太低会让建筑站着就碎；这也是本页不启用它的原因。
ct-s3-p4 = world_step 自己推进每个颗粒体，所以同一帧不要再调 softGranularStep，否则瓦砾堆会走两次。帧内新生的谷物还没有代理球，要等下一次 softGranularEnableCollision 重新同步，而那个调用会重建全部代理，别每帧调。两个 apply 计数都是每次调用的语义。
ct-s4-title = 4. 数出塌了几栋
ct-s4-p1 = 塌楼的可靠信号是网格自己的 isFractured：它在断裂完成时翻转，之后一直为真。要在 step 之后读，因为自动路径可能在 world_step 内部就把楼拆了。返回 false 时还要看错误槽，因为未知 id 同样回答 false，只是同时把 ERR_NOT_FOUND 写进槽里。
ct-s4-p2 = 两个 apply 计数不是塌楼数。out_body_count 是本次调用吃到非零风力的动力学刚体数，out_impact_count 是本次调用落下的冰雹冲量数；碎块和瓦砾堆的代理球进入刚体循环后，两者都会跳高，所以它们描述负荷，不描述结果。刚体状态是另一路信号，但只对你还持有句柄的刚体有效，而且 Fixed 与已销毁都用 1 回答，必须配合错误槽。
ct-s4-p3 = 撞击损伤是第三个计数器，单位是牛·秒；本页没有启用自动路径，所以它停在创建时的值。瓦砾总量看颗粒体的粒子数：它返回无符号值，未知 id 得到的是 0xFFFFFFFF 而不是 -1，所以用 long 接、按无符号判断。参考面积是全局一个值，碎块和代理球也吃同一个值，这也是本页把它压到 4 平方米的原因。
ct-s5-title = 5. 刚体在帧内消失之后
ct-s5-p1 = 刚体有三种死法，都会在帧内完成：宿主调 worldRemoveRigidBody、宿主调 fractureMeshBodyTrigger 或 setStress、以及 world_step 内部的自动断裂。断裂这条路径不会留下空壳：源刚体被移除并换成谷物或碎块，网格 id 继续存在，isFractured 翻成 true，而源刚体的句柄从创建起就没有交给 Java。
ct-s5-p2 = 对你还拿得到句柄的刚体，销毁后 rigidBodyGetStatus 仍然返回 1（Fixed），同时把 ERR_NOT_FOUND 写进错误槽；活着的固定刚体也是 1，但错误槽是 0。位姿读取更隐蔽：对已销毁的句柄它会往缓冲里写 (0, 0, 0) 再设错误码，而不是保留旧值，照着旧数组读就会把刚体瞬移到原点。
ct-s5-p3 = 所以每帧读完状态或位姿都要查一次 abiLastErrorCode，看到 3 就把这个句柄从数组里删掉。楼用网格 id 跟踪，不要为它缓存刚体句柄；碎片是新的刚体、新的句柄，旧句柄不能复用；瓦砾堆的 id 始终有效，用 softGranularParticleCount 看它涨了多少。计数不会回补：帧内断掉的楼不计入它断之前那次 apply 的计数，只出现在下一帧。
ct-s5-p4 = 清场按依赖顺序来：先对每个网格 id 调 fractureMeshBodyRemove（已经断裂时是空操作），再按注册时的 id 调 disasterRemove，最后 worldDestroy。已经销毁的刚体不要重新启用，碎块也不是可寻址的旧刚体：它们只作为新刚体和瓦砾堆里的谷物存在。
ct-s6-title = 6. 完整的城市模拟
ct-s6-p1 = 下面是一个完整程序：地面、瓦砾堆、六栋断裂网格、三个灾害源、按 1/60 秒跑的 600 帧、每 120 帧打印一次塌楼数、瓦砾数与两个计数，最后是依赖顺序的清场。
ct-s6-p2 = 想改行为就改三处：把阈值 2000 调低会让台风也参与破楼，把龙卷的 core_radius 从 12 调大能让漏斗一次覆盖更多栋，把 grain_radius 与 grain_mass 改成混凝土碎块的量级会让瓦砾堆更重；帧顺序不要动。
flt-tag = // 教程 · 碰撞过滤
flt-title = 碰撞过滤与分层
flt-desc = 搭建一个小场景：子弹穿过队友，玩家停在世界几何上，触发器能被查询命中却不推动任何东西，并手动关闭一对碰撞体。
flt-intro = 过滤是数据而不是代码分支：每个碰撞体带两组掩码和一个传感器标志，世界保存一个逐对开关，每次查询也自带过滤器，只能从这一次调用的结果里减掉一个碰撞体或一个刚体。
flt-s1-title = 一个碰撞体，两组掩码，双向测试
flt-s1-lead = 碰撞组是一个成员掩码加一个过滤掩码。成员掩码说明碰撞体是什么，过滤掩码说明它接受什么，ABI 用与测试构造这组配对，所以只有双方的成员都命中对方的过滤时，这一对才交互。
flt-s1-test = 一侧就足以拆掉一对：只要子弹的过滤里没有队友组，无论队友的过滤多宽，子弹都碰不到队友。
flt-s1-default = 通过构建器 API 创建的碰撞体初始成员全一、过滤全一，所以在设置函数替换之前它会和一切交互。全零的 ColliderRequest 正好相反：两个掩码都是零，这个碰撞体永远不交互。
flt-s1-noread = 这两组掩码在这里只写不读：ABI 有构建器设置函数和插入后设置函数，但没有任何 getter 返回掩码，宿主必须自己保存一份。
flt-s1-java = Java 在同一位置调用 colliderBuilderSetCollisionGroups 和 colliderBuilderSetSolverGroups 完成插入前的写入，插入后用活动句柄调用 colliderSetCollisionGroups 和 colliderSetSolverGroups；两个 int 参数依次是成员掩码和过滤掩码。
flt-s2-title = 三层过滤，三种后果
flt-s2-lead = 碰撞组、求解组和逐对开关看起来相似，其实不同：每一个从受影响的碰撞对上拿走的东西都不一样。
flt-s2-col-layer = 层次
flt-s2-col-gates = 去掉什么
flt-s2-col-still = 仍然发生什么
flt-s2-r1-layer = 碰撞组
flt-s2-r1-gates = 碰撞对的创建，测试失败的对既不是接触也不是相交
flt-s2-r1-still = 两个碰撞体仍然响应查询，因为查询只有在 use_groups 置位时才读这组掩码
flt-s2-r2-layer = 求解组
flt-s2-r2-gates = 已经存在的碰撞对里的刚体冲量，仅此而已
flt-s2-r2-still = 这对碰撞体仍会被创建，仍会上报接触事件；宽阶段故意不测试这组掩码
flt-s2-r3-layer = 逐对开关
flt-s2-r3-gates = 精确的一对碰撞体，不管两组掩码怎么说
flt-s2-r3-still = 该设置跨每一帧保留，这对碰撞体的接触流形在下一帧被清除；查询从不参考它
flt-s2-note = 想让两个碰撞体重叠却不互相推，求解组是最省事的办法：把这对留在碰撞掩码里，从求解掩码里拿掉。
flt-s3-title = 传感器响应查询，却不推动
flt-s3-lead = 传感器标志把碰撞体变成触发体积。涉及传感器的碰撞对进入相交图而不是接触图，所以它只报告重叠，从不产生冲量。
flt-s3-graph = 可以在构建器上设置这个标志，也可以插入后设置，或者填写 ColliderRequest 的 is_sensor 字段。这个标志不可读回。
flt-s3-col-bit = flags 取值
flt-s3-col-sees = 查询丢掉什么
flt-s3-flag-1 = 固定刚体和无父碰撞体
flt-s3-flag-2 = 运动学刚体
flt-s3-flag-4 = 动态刚体
flt-s3-flag-8 = 传感器，结果只剩实体
flt-s3-flag-16 = 实体，结果只剩传感器
flt-s3-query = flags 原样传给引擎的查询过滤掩码，取零时什么都不过滤：flags 为 0 时传感器和普通碰撞体一样被返回，触发器就是这样被查到的。
flt-s3-noread = 传感器标志同样只写：它在构建时或插入后设置，没有任何 getter 读回它。
flt-s3-java = Java 里对应的两个写入是 colliderBuilderSetSensor 和 colliderSetSensor；int 参数为 1 表示传感器，为 0 表示实体。
flt-s4-title = 关闭一对碰撞体，以及查询看到什么
flt-s4-lead = world_set_collision_enabled 关闭两个指定碰撞体之间的碰撞检测，不管它们的掩码、求解组或两者之间的关节。它不返回值，也没有读取当前设置的 getter。
flt-s4-nobinding = mps-jni 没有为这个调用导出绑定，所以 Java 宿主无法关闭一对碰撞体；在 JVM 上可用的手段是两组掩码和下面的逐次查询排除。
flt-s4-queries = 查询过滤器最多减掉一个碰撞体和一个刚体，各自带一个开关，并且只对这一次调用有效。它也可以带一组组掩码，只有在 use_groups 非零时才测试。
flt-s4-one = 逐对开关对查询不可见：被关闭的一对仍然各算一次命中，因为查询过滤器里没有逐对映射，只减掉它指名的东西。
flt-s4-java = 在 Java 里，查询过滤器是形状之后的八个位置参数：flags、memberships、filter、useGroups、excludeCollider、useExcludeCollider、excludeRigidBody、useExcludeRigidBody。
flt-s5-title = 完整的过滤场景
flt-s5-lead = 一个程序搭出世界、玩家、传感器、队友、子弹和两个道具，关闭一对碰撞体，步进两秒，并打印每一层的结果。
flt-s5-groups = 四个组位是本场景自己的标签。引擎只保存收到的 32 位掩码，某一位的含义完全由调用方决定。
flt-s5-what = 第一行的四个数字是玩家高度、队友 x、子弹 z 和道具高度；接下来的行统计探针命中数，每减掉一个东西就能看到命中少一次。
gr-tag = 实战教程 · 颗粒
gr-title = 颗粒碎屑与沙堆
gr-desc = 一片能堆出坡角的 DEM 颗粒云，以及小碎块并入沙堆、而不是变成刚体碎片的破碎网格。
gr-intro = 本章沿着 C ABI 的颗粒入口与它们在 Java 侧的名字走一遍：softGranularCreate 与 softGranularAddParticle 建出沙堆，worldStep 推进它，破碎网格的碎块通过 debris 链接改道进入沙堆，最后是每步之后宿主读取的计数。接触模型是带库仑摩擦的径向弹簧，所以颗粒云能堆出坡角，而不是像水一样流开。
gr-s1-title = 1. 一个颗粒体，逐颗添加
gr-s1-p1 = 沙堆就是一个 DEM 颗粒体：一张球形颗粒的平表，颗粒之间靠径向弹簧互相推开，并用库仑摩擦抑制滑动。granular_create 用一个重力向量和接触参数建出这个体，Java 侧的名字是 softGranularCreate，返回的 id 是从零开始的密集索引。
gr-s1-p2 = 重力属于颗粒体而不是世界，所以即使世界的重力为零，颗粒云也会下落；通常直接传世界的重力向量。id 是世界内部颗粒列表的下标，在世界存活期间一直有效且不会被复用，本 ABI 里也没有销毁单个颗粒体的入口。
gr-s1-p3 = 每颗颗粒用位置、速度、质量和半径追加，返回它的索引，Java 侧失败为 -1。请在第一次步进之前把堆建好：颗粒云按颗粒顺序遍历，所以追加顺序就是成对循环看到的顺序，重复运行的结果因此保持一致。
gr-s2-title = 2. 每个参数控制什么
gr-s2-p1 = softGranularCreate 的参数就是整片颗粒云的材质：它们只存一次，每一步都复用，所以同一世界里两个颗粒体只要在这里取值不同，就能分别表现得像干沙和湿砾石。
gr-s2-t-h1 = 参数
gr-s2-t-h2 = 作用
gr-s2-t-r1c1 = particle_radius
gr-s2-t-r1c2 = 以米为单位的半径，在创建时检查：必须有限且大于零。颗粒云并不保存它，因为每颗颗粒追加时自带半径。
gr-s2-t-r2c1 = normal_stiffness
gr-s2-t-r2c2 = 法向弹簧刚度，单位牛每米，必须大于零。请让 k 除以颗粒质量再乘以 dt 的平方小于 1，否则显式积分会过冲，沙堆会炸开。
gr-s2-t-r3c1 = normal_damping
gr-s2-t-r3c2 = 法向阻尼，单位牛秒每米，可以为零，大小与沿接触法向的接近速度成正比。取值太小，堆会一直抖而不是静下来。
gr-s2-t-r4c1 = friction
gr-s2-t-r4c2 = 库仑系数 mu，可以为零。切向力被限制在 mu 乘 法向力大小以内，正是它让沙堆保住坡角而不是流走。
gr-s2-t-r5c1 = tangential_damping
gr-s2-t-r5c2 = 0 到 1 之间的系数，在库仑截断之前缩放相对切向速度；取 0 时只剩下对无阻尼滑动的纯库仑上限。
gr-s2-t-r6c1 = gravity
gr-s2-t-r6c2 = 颗粒体的加速度，单位米每二次方秒，在接触力之外作用于每颗颗粒。
gr-s2-p2 = 质量和半径是每颗颗粒的属性，不是颗粒体的，所以一片云里可以混粗沙与细沙。两颗粒的中心距小于两者半径之和即接触；邻域搜索只用整个体中最大的半径来决定网格尺寸。
gr-s2-p3 = 稳定性限制和所有显式积分一样：弹簧很硬、dt 很大或颗粒很轻时就需要子步。抖个不停、静不下来的云通常是法向阻尼不足；像水一样流开的云通常是摩擦不足。
gr-s3-title = 3. 一次步进做了什么
gr-s3-p1 = world_step 在刚体流水线之后，用这一帧的 dt 推进世界里的每个颗粒体。顺序是关键：先把颗粒位姿写进代理刚体，跑刚体求解器，再把接触后的位姿读回颗粒，最后才在被修正过的云上跑 DEM 积分，因此碰撞响应不会被积分覆盖。
gr-s3-p2 = granular_step 是自定义子步循环的手动钩子：一个体、一个 dt；dt 非正或非有限时返回 false 并置 ERR_INVALID_ARGUMENT，id 不存在时置 ERR_NOT_FOUND。它接受任何正的有限 dt；world_step 则拒绝超过一秒的 dt。同一帧两者都调，这片云就被推进两次。
gr-s3-p3 = 把颗粒云变成地上的沙堆靠碰撞耦合：softGranularEnableCollision 为每颗颗粒建一个重力缩放为零的动态代理刚体和一个球形碰撞体，代理碰撞体继承 DEM 摩擦。请在颗粒都加好之后再启用；之后再追加颗粒不会扩展代理集合，除非再次调用，而再次调用会先拆掉旧集合，再按当前数量重建。
gr-s3-p4 = 没有邻居的颗粒就是在颗粒体重力下的解析自由落体。云还会被兜住：一步结束时，速度或位置已经非有限的颗粒会被重置到世界原点、速度归零；平方距离非有限的成对粒子会被跳过，以免污染同一网格里的其他颗粒。
gr-s4-title = 4. 把小碎块改道进沙堆
gr-s4-p1 = fracture_mesh_body_link_granular_debris 决定一个破碎网格的碎块去向。规则是对每个碎块做一次尺寸判断：最大半轴小于 size_threshold 的碎块变成链接颗粒体里的一颗颗粒，而不是刚体碎片。达到或超过阈值的碎块仍是刚体，所以一块玻璃可以同时炸出会弹跳的块和并入沙堆的粉尘。
gr-s4-p2 = 颗粒的质量和半径是调用方给的，不从碎块体积推算：链接并不知道材质，否则厚碎片和薄薄一片会得到相同质量。在颗粒 id 位置传 -1 就是解链，其余参数随之被忽略。
gr-s4-p3 = 链接在设置时就检查：阈值、质量或半径非有限或非正会被 ERR_INVALID_ARGUMENT 拒绝；id 不对应任何破碎网格是 ERR_NOT_FOUND；已经破碎过的体是 ERR_UNSUPPORTED；颗粒 id 不对应这个世界的任何颗粒体也是 ERR_NOT_FOUND。设置之后，链接对所有触发路径都生效：手动触发、应力与 Griffith 阈值、疲劳触发、冲击损伤累加器，以及接触力扫描。
gr-s4-p4 = 生成本身是尽力而为：触发时只有当那个颗粒体仍然存在才会加入颗粒，目标缺失不会让触发失败。本 ABI 没有销毁单个颗粒体的入口，所以 id 在世界存活期间一直有效，这道判断是防御性的；指向不存在的颗粒 id 的链接会在设置链接时就被拒绝，而不是拖到之后。
gr-s5-title = 5. 每步之后的计数
gr-s5-p1 = 一步之后有两个计数描述沙堆。softGranularParticleCount 以无符号值回答一个体的颗粒数；id 不对应任何体时回答 u32::MAX，Java 包装原样返回这个值而不是映射成 -1，所以宿主不能用有符号比较去判断。
gr-s5-p2 = softGranularReadParticles 是批量读取：它返回真实总数，而不是复制了多少个；容量传零只报告这个总数，宿主就用它来估算缓冲区大小。两个输出指针都可以为空来跳过某个通道；缓冲区偏短时会被截断，但总数照旧返回，所以调用方可以扩容后再读一次。
gr-s5-p3 = 另一个计数来自破碎侧：worldAutoFractureFromContactForces 返回这次调用弄碎了多少个破碎体，并在上限之内写出它们的 id。它消费这一步的接触力队列，所以应当放在每次 world_step 之后调用一次；没有内容可报时回答零。对单个体而言返回 true 就是全部答案：拿不到碎片数量，链接究竟加了多少颗粒，要看两次颗粒计数之差。
gr-s6-title = 6. 完整场景
gr-s6-p1 = 下面的场景把它们拼起来：一层体素地面、由三层 32 乘 32 颗粒铺成的沙床、沙床上方一块预切成 64 格的玻璃板、阈值为 12 厘米的 debris 链接，以及一个循环：步进世界、消费破碎计数、把沙堆读回。低于阈值的碎块以与沙床相同的质量和半径并入沙堆，玻璃板的材质沿用破碎一章的值。
pt-tag = 教程 · 轨道摄动
pt-title = 轨道摄动：十天的漂移
pt-desc = 一次长跑看清什么改变了轨道：场的阶数、作为点源的月球与太阳、以及积分器有界的能量误差。半长轴漂移、交点进动与近地点幅角的长期变化从状态读回，并与解析 J2 速率对照。
pt-intro = 本章让一颗探测器飞十天，并把三件事与理论对照：半长轴移动了多少、交点退行得多快、近地点幅角转得多快。程序打印的每个数都来自状态读回；正文里的每个理论值都由本章给出的公式算出，并标注为解析值。最后一节是完整程序。
pt-s1-title = 1. 什么在改变轨道
pt-s1-p1 = 引力模型由距离选择，而不是由一个开关决定：mps-cosmos 在每次求值时按归一化半径 r / R_eq 在四个模型里挑一个。四个分支按顺序判断，先命中的生效，所以一条轨道可以一生都在同一个分支里，也可以在抬升时跨进另一个分支。
pt-s1-th1 = r / R_eq
pt-s1-th2 = 使用的模型
pt-s1-th3 = 读取什么
pt-s1-r1a = 小于 2，且扁率大于 0（先判）
pt-s1-r1b = 椭球闭式解
pt-s1-r1c = 天体的赤道半径与极半径，J2 由扁率导出
pt-s1-r2a = 小于 10，且阶数不小于 2、C 表非空
pt-s1-r2b = 球谐展开
pt-s1-r2c = C-bar 与 S-bar，阶数 2 到 min(请求阶数, 8)
pt-s1-r3a = 小于 100
pt-s1-r3b = 带谐项 J2 到 J6
pt-s1-r3c = 天体的 j2 到 j6，无论请求了哪一阶
pt-s1-r4a = 其余（100 及以上）
pt-s1-r4b = 点质量加 J2
pt-s1-r4c = 只读 j2
pt-s1-p2 = 地球的表只到 8 阶，单极项之外最大的一项就是 C-bar 2,0 = -0.484165371736e-3。在 4-pi 归一化下，2 阶带谐系数就是带谐分支所称的 J2：负根号 5 乘以 C-bar 2,0 得 1.082626683553e-3，与 EARTH_J2 只差 3e-12（相对），所以对带谐项来说，逐阶与 J2 到 J6 是同一句话。
pt-s1-p3 = 在试验轨道的近地点 r = 1.98e7 m 处，半径是 3.104355 个地球赤道半径（远地点为 3.167069），所以真正跑的是球谐分支。这里 J2 项是单极项的 1.5 J2 (R / r)^2 = 1.6516e-4，这就是为什么一天只能让交点走约十分之一度。
pt-s1-p4 = 半径小于 1 m 时走的是软化，而不是第五个分支：点质量加速度换成 Plummer 形式，连续衰减到零，不再在 1 m 处从满值跳到零。椭球与球谐这两个分支所用的公式入口返回的是含离心项的体固加速度，力定律把离心项减掉，送进积分器的才是惯性系引力。
pt-s2-title = 2. 世界与阶数
pt-s2-p1 = 每个阶数一个世界，其余完全相同：步长 10 s（ABI 上限）、8 次求解迭代、不做 CCD、积分模式 2（Yoshida4）、1 个子步、不做 n 体软化。地球被登记两次是有意的：一次作为中心天体（阻力与诊断的参考），一次作为给定阶数的引力场。探测器从近地点出发，速度由活力公式给出，所以初始的 a、e、i 就是想要的，不是猜的。
pt-s2-p2 = 阶数是请求，不是承诺：场会把请求截断到天体自己的 max_degree，地球是 8，所以请求 12 阶实际飞的是 8 阶。请求 2 阶，才是上面两条解析 J2 速率描述的那次运行；3 到 6 阶加进来的正是带谐分支在 10 到 100 个半径处会用的那些项。
pt-s2-note = cosmos_world_add_celestial 返回该源在世界里的序号，参数非法时返回 -1；它有同名的 Java 入口 cosmosWorldAddCelestial，三个参数完全一样。
pt-s2-p3 = cosmos_world_create 同时定下了整个运行期间的步进选项：积分序号、子步数与软化平方项。之后没有任何入口能改它们，所以要比较不同的积分器只能重建世界。
pt-s3-title = 3. 月球与太阳作为点源
pt-s3-p1 = 自适应引力场不是唯一的作用力。第三个天体登记为一个 n 体点源，规则对每个源都一样：gm 等于 G 乘以质量，远场按单极子算，源不会吸引自己。月球插成一个动力学天体，于是它按自己的轨道运动；add_n_body 再把已经插入的天体连同千克质量登记成源。太阳固定放在 +x 方向的 1 AU 处，插入与登记在同一次调用里完成。
pt-s3-p2 = 量级是解析的。用 MOONS[0] 的 gm = 4.9028e12 m^3/s^2、距离 3.844e8 m：地球处的直拉是 3.3180e-5 m/s^2，跨过 2.0e7 m 轨道的潮汐差是 2 GM r / d^3 = 3.4527e-6 m/s^2。太阳的 gm = 1.3271244004193938e20 m^3/s^2、距离 1 AU = 1.495978707e11 m：直拉 5.9301e-3 m/s^2，潮汐 1.5856e-6 m/s^2。两个入口要的质量是 gm / G：7.345789072e22 kg 与 1.988409871e30 kg。
pt-s3-p3 = 为什么不用 add_moon：它按 MOONS 的下标（0 就是月球）登记一个点质量月球，但会把源锚定在世界原点，而没有任何 cosmos 入口能移动天体源，于是探测器会在离地球中心 0 m 处感受到月球的 GM。为什么太阳用固定天体而不用引力场：天体源同样锚定在原点，那样登记的太阳会与地球重合。
pt-s3-p4 = 坐标系是钉在原点上的地心系，所以太阳那 5.9301e-3 m/s^2 被完整感受到，不会被地球自身朝太阳的下落抵消。长弧上塑造轨道形状的是潮汐梯度；本章比较的是有源与无源两次运行，账目因此仍然诚实。
pt-s4-title = 4. 读回轨道与解析速率
pt-s4-p1 = 每步三条入口：cosmos_body_translation_out 与 cosmos_body_linvel_out 取状态，cosmos_eccentricity_vector 取近地点方向。由状态得：a 由活力公式，比能量，e 与近地点幅角由偏心率向量，倾角与交点由 h = r x v。这就是内置的元素重建；Rust 侧同样的量是 mps_cosmos::orbit::elements_of、energy_of 与 angular_momentum_of。
pt-s4-p2 = 对照用的两条速率是 mps-formula 的解析 J2 长期项，以 space_sgp4_j2_secular_rates 发布，并取 p = a (1 - e^2)：交点速率等于 -1.5 J2 n (Re/p)^2 cos i，近地点幅角速率等于 0.75 J2 n (Re/p)^2 (5 cos^2 i - 1)。同一报告里的第三项 mean_motion_dot 按设计恒为 0.0。
pt-s4-p3 = 代入 a = 2.0e7 m、e = 0.01、i = 45 度：n = sqrt(gm/a^3) = 2.232152665e-4 rad/s（周期 28148.546 s），p = 1.9998e7 m，(Re/p)^2 = 0.1017219，公共因子 1.5 J2 n (Re/p)^2 = 3.6872989e-8 rad/s，于是交点速率为 -2.607314056e-8 rad/s，即 -0.129071 度/天；近地点幅角速率为 +2.765474175e-8 rad/s，即 +0.136901 度/天。十天分别是 -1.29071 度与 +1.36901 度。这些都是解析值。
pt-s4-p4 = 测得的速率不会精确相等：密切交点在轨道周期上摆动，有限弧长只能把这个摆动平均掉一部分；第三体还会加上自己的慢项。2 阶那次运行才是最接近公式描述的一次，所以打印把实测列与解析列并排放。
pt-s5-title = 5. 步进选项与有界的能量误差
pt-s5-p1 = 能量检查需要一个保守的运行：没有第三体、也没有配置阻力时，场是静态的（天体源不带自转），辛积分器必须把比能量留在一个带里，而不是一路走开。程序打印这次运行里相对能量误差的最大值与最后值；有界的意思是最后值不等于步数乘以单步误差。
pt-s5-p2 = 比能量是 0.5 v^2 - gm / r，也就是 mps_cosmos::orbit::energy_of 从状态返回的那个量。月球与太阳一开始对探测器做功，它就不再守恒，所以第三次运行把它当信息打印，而不是当检查。
pt-s5-th1 = orbit_integration
pt-s5-th2 = 积分模式
pt-s5-th3 = 单步能量误差（本 crate 文档值，一次近地轨道绕行的量级）
pt-s5-r1 = 半隐式欧拉，约 1e-5；只作兼容与参考路径
pt-s5-r2 = 二阶辛，约 1e-10
pt-s5-r3 = 四阶辛，约 1e-14，默认模式
pt-s5-r4 = Yoshida4 加 Kahan 补偿的增量累加，长弧舍入从约 sqrt(N) 倍降到约 1 倍
pt-s5-r5 = 八阶辛，15 个 McLachlan 阶段，约 1e-16，接近 f64 极限
pt-s5-r6 = ForestRuth8 加 Kahan 补偿的增量累加
pt-s5-p3 = 同一次调用上还有两个步进旋钮：verlet_substeps 把一个 dt 拆成那么多内部小步（子步越多相位误差越小，头部把它的作用范围限定在 Verlet 路径），n_body_softening_sq 是加在每个 n 体分母上的 Plummer epsilon 平方，0 表示不软化。步长超过 10 s 会返回 -4 且什么都不推进，所以长弧只能是很多短步，不能是几个长步。
pt-s6-title = 6. 完整长跑程序
pt-s6-p1 = 完整程序把前面各段按顺序合起来：常量、元素重建、一次运行、以及调用九次的主函数。它只包含 cosmos.h，公式层因此不需要第二个头文件；它在每条失败路径上销毁世界并返回 1，成功路径返回 0。
pt-s6-p2 = 值得看的顺序：先看 2 到 6 阶那五次的实测交点速率彼此差多少，再看加进月球与太阳后这个差距变大还是变小，最后看三次保守运行的最后能量误差与最大误差之比。前两个问题由场回答，第三个由积分器回答。
rd-tag = 教程 · 布娃娃
rd-title = 关节链布娃娃：先摆姿势，再让它倒下
rd-desc = 五条关节链拼成一个布娃娃：关节目标维持平衡姿势，四个多体关节把四肢缝到躯干上，然后切断伺服、解锁基座，让布娃娃顺着楼梯摔下去。
rd-intro = 一个关节链只用一次调用就建出整条串联链：一个固定基座链节、沿一个方向排开的球形链节，以及相邻链节之间带隐式伺服弹簧的旋转关节。本页用五条这样的链拼一个布娃娃，用关节目标保持平衡姿势，然后让它变软并顺着楼梯摔下去。下面出现的每个入口与参数都对照生成的头文件 rigid_body.h 与已发布的 Java 类 MPSNative 核对过。
rd-s1-title = 一次调用创建了什么
rd-s1-p1 = articulation_body_create 接收一个基点、一个链方向、一个关节轴、2 到 256 之间的链节数量、链节半径、链节质量、最多 link_count 减一个目标角度、一个刚度与一个阻尼；它返回一个稠密 id，0 就是一个真实的关节链。
rd-s1-p2 = 每个链节是一个给定半径的球形碰撞体，密度为零，质量以附加质量的形式给出，相邻链节中心沿方向相距两个半径。关节位于两个球共享的边界上，这次调用会为每个关节关闭接触。链节 0 天生是固定的，所以一条链是立在固定基座上的木偶，而不是自由物体。
rd-s1-tab1-h1 = 入口
rd-s1-tab1-h2 = 返回值
rd-s1-tab1-h3 = 失败
rd-s1-tab1-r1c1 = articulation_body_create
rd-s1-tab1-r1c2 = 新的 id，一个稠密 u32，0 是合法值
rd-s1-tab1-r1c3 = u32 最大值，并写入线程错误槽
rd-s1-tab1-r2c1 = articulation_body_link_handle
rd-s1-tab1-r2c2 = 某个链节打包后的刚体句柄，索引 0 是基座
rd-s1-tab1-r2c3 = 0，并写入错误码
rd-s1-tab1-r3c1 = articulation_body_link_count
rd-s1-tab1-r3c2 = 这条链有多少个链节
rd-s1-tab1-r3c3 = 未知 id 返回 u32 最大值
rd-s1-tab1-r4c1 = articulation_body_set_joint_target
rd-s1-tab1-r4c2 = 弹簧静止位置移动后返回 Bool TRUE
rd-s1-tab1-r4c3 = Bool FALSE，并写入错误码
rd-s1-p3 = 这四个入口就是关节链的全部表面：头文件没有声明销毁入口，也没有取关节句柄的入口，所以一条链会一直存在到它所属的世界被销毁。链真正暴露出来的是链节，而链节句柄就是普通的刚体句柄，因此所有 rigid_body 入口、所有力入口和碰撞体插入都对它照样适用。
rd-s1-p4 = 有两个参数需要提醒。伺服弹簧以刚度和静止位置的形式存在关节里，而阻尼参数只做范围检查、随后并不转发，所以通过 C ABI 建的链伺服阻尼为零；Java 入口甚至不提供这个参数，直接传零。刚度在创建时就固定：表面里没有任何入口以后能重写它，而 articulation_body_set_joint_target 只移动静止位置。
rd-s2-title = 五条链，一棵树
rd-s2-p1 = 一条链不能分叉，所以布娃娃由五条链组成：骨盆、胸、头组成的躯干，两条根在胸表面的手臂，两条根在骨盆下方的腿。五条链用同一个伺服刚度创建，因为这个数字之后改不了。
rd-s2-p2 = 每条链创建时都钉在自己的基座上。用一个多体关节把某条肢体的根缝到躯干链节上，这条肢体就成为躯干的子节点，而不再是独立的链；这个关节也正是肩或髋弯曲的地方。
rd-s2-p3 = 方向同时决定了伸展范围：第 i 个链节离基座 i 个间距，所以半径 0.12 米的三链节手臂，它的手离根部 0.48 米。镜像的链要镜像的目标，这也是两条手臂唯一的差别。
rd-s2-p4 = 缝合关节上关闭了接触，正如关节链对它自己的相邻链节所做的那样，因为两个根一开始就挨着。缝好的根仍然是固定的，所以在第一次步进前把它设为动态：合并后的树只能移动动态链节。
rd-s2-p5 = 顺序是：创建、缝合、释放各根，然后才开始步进。
rd-s3-title = 平衡姿势
rd-s3-p1 = 目标值是伺服弹簧拉向的角度，创建时传入的数组在一步都不用走的情况下就定下初始姿势。目标按关节索引，关节 i 位于链节 i 与链节 i 加一之间，所以三链节的链需要两个目标。
rd-s3-p2 = 指向负 x 的链需要镜像的目标。链反向时关节轴并不会跟着变，所以同一个正角度抬起一条手臂、压低另一条，另一侧因此要把每个值取反。
rd-s3-p3 = 运行期重新设目标使用同一个关节索引，并复用已存的刚度；整条链会被唤醒，新静止位置立刻生效，而被拒绝的调用会让弹簧停在原处并写入错误码。
rd-s3-p4 = 没有任何入口能把关节角度读回来。布娃娃身上诚实的读数是链节位姿：链节句柄交给 rigid_body_get_translation_out 或 rigid_body_get_rotation_out，关节角就是这两个位姿之差。
rd-s3-p5 = 伺服是弹簧，不是带力矩预算的控制器：刚度决定它多用力对抗重力，目标离当前角度越远，力矩就成比例地越大。姿势下沉就把刚度调高，但同一个数字会在整条链的生命周期里驱动它的每一个关节。
rd-s4-title = 读回结构并给链节装上外形
rd-s4-p1 = 两个读入口描述结构：链节数量和按索引取的一个链节句柄。其余一切都通过刚体表面来问，因为链节句柄就是普通的打包刚体句柄。
rd-s4-p2 = 两条失败路径并不相同，Java 也不替它掩饰。链节句柄失败会变成负一，因为 C 侧返回零，而不存在为零的刚体句柄。链节数量完全不做翻译，所以未知 id 的哨兵值到 Java 是 4294967295，而不是负一。
rd-s4-p3 = 外形走普通的碰撞体路径。链节已经带一个密度为零的球形碰撞体，所以再加一个密度为零的碰撞体不会增加质量，只是把轮廓做得更像人；密度别乱填，否则每个关节都会变重。
rd-s4-p4 = 胶囊是两个点加一个半径，引擎从这两个点读出轴向，所以沿 y 的骨头把第二个点写在正 y 上即可，不需要任何旋转。
rd-s4-p5 = 链在它创建的每个关节上都关闭了接触，所以一根伸进下一个链节的骨头仍然不会与它碰撞。骨头开始与别的链、楼梯和世界发生作用。
rd-s5-title = 松手：解锁根，切断伺服
rd-s5-p1 = 两个开关把木偶变成会摔的布娃娃。钉子是链节 0，rigid_body_set_status 把它改为动态；下一步多体根就变成自由关节，这正是整棵树能平移和旋转的原因。
rd-s5-p2 = 变软是第二个开关。关节链表面没有改弹簧增益的入口，所以只能走多体表面：把某个轴上的弹簧力上限设为零，该轴就不产生任何力，而弹簧参数原样保留。它需要的句柄正是关节链从不交出来的那个，但多体关节以它的子刚体为键，两族句柄又用同一种方式打包索引与代号，所以第 i 个链节打包后的句柄就指向驱动它的那个关节。
rd-s5-p3 = 先切伺服再解锁钉子，这样第一步下落时关节已经自由。冲量只是把布娃娃推向楼梯，免得它瘫在平台上。
rd-s5-tab2-h1 = 问题
rd-s5-tab2-h2 = 关节链
rd-s5-tab2-h3 = 脉冲关节
rd-s5-tab2-r1c1 = 一次调用建了什么
rd-s5-tab2-r1c2 = 整条链：基座、链节、关节和伺服
rd-s5-tab2-r1c3 = 你已经持有的两个刚体之间的一根关节
rd-s5-tab2-r2c1 = 电机住在哪里
rd-s5-tab2-r2c2 = 创建时就烘进关节的弹簧
rd-s5-tab2-r2c3 = 关节上的电机，每一步都能重写
rd-s5-tab2-r3c1 = 运行期改目标
rd-s5-tab2-r3c2 = articulation_body_set_joint_target 只移动静止位置
rd-s5-tab2-r3c3 = world_joint_set_motor 重写目标、刚度、阻尼和力上限
rd-s5-tab2-r4c1 = 如何变软
rd-s5-tab2-r4c2 = 把第 i 个链节背后那个多体关节的弹簧力上限设为零
rd-s5-tab2-r4c3 = 写刚度为零，也就是当初设定电机的那次调用
rd-s5-p4 = 这个对比不是排名。关节链路径用一次调用换来稳定的串联链，代价是固定的根、一辈子不变的刚度和读不到句柄的关节；脉冲路径每根关节多花一次插入，却把每个句柄和每个增益都交还给你。
rd-s5-p5 = 脉冲路径也有代价：低惯量链节上的显式位置电机注入能量，这正是关节链选择隐式弹簧的原因，所以手工搭的布娃娃通常需要限位和仔细挑过的增益。
rd-s6-title = 完整场景
rd-s6-p1 = 下面的程序就是整个布娃娃：一个平台和五级台阶、五条链、四个缝合关节、链节上的骨头、三秒站立姿势和十秒下落，每两秒打印一次骨盆位置。
rd-s6-p2 = 场景里的数字是美术与调参选择，不是引擎限制；限制是第一节里那些。布娃娃大约 1.7 米高，每级台阶下落 30 厘米，一个刚度驱动所有关节。
rd-s6-p3 = 看什么：解锁之前骨盆停在 y 1.00，因为链节 0 是固定的；解锁之后 y 下坠、z 增大，布娃娃从平台滚下楼梯。任何一步出现错误码，就说明某个入口拒绝了参数，程序会停下，而不是继续打印一个看起来合理的数字。
rd-s6-p4 = 如果某条肢体朝反方向折，是目标符号错了，不是物理错了。如果布娃娃在下落前就下沉，调高伺服刚度；如果抖动，说明伺服在跟接触打架，这跟脉冲路径需要的是同一套调参循环。
re-tag = / 教程
re-title = 返回舱再入与着陆
re-desc = 一枚直径 4 m 的返回舱用 105.3 m/s 的反推制动离开 400 km 圆轨道，在 US Standard Atmosphere 1976 里受二次阻力下落，最后靠一条每一步重新给出的着陆制动律把速度压到地面为零。
re-s1-p1 = 本页把一枚返回舱从 400 km 圆轨道一路送到地面静止，引用的每个数字都来自引擎本身：离轨制动走 cosmos_apply_body_burn，下降段密度由 cosmos 阻力路径求值的 US Standard Atmosphere 1976 给出，最后一脚制动是同一个入口反着用。
re-s2-title = 轨道与离轨制动
re-s2-p1 = 把近地点压到 40 km 就够了：返回舱只需要进入大气，不用飞完这条椭圆。
re-s2-t1-h1 = 量
re-s2-t1-h2 = 数值
re-s2-t1-h3 = 计算
re-s2-t1-r1c1 = 400 km 圆轨道速度
re-s2-t1-r1c2 = 7 668.6 m/s
re-s2-t1-r1c3 = sqrt(3.986004415e14 / 6 778 136.3)
re-s2-t1-r2c1 = 转移椭圆半长轴
re-s2-t1-r2c2 = 6 598 136.3 m
re-s2-t1-r2c3 = (6 778 136.3 + 6 418 136.3) / 2
re-s2-t1-r3c1 = 制动后 400 km 处速度
re-s2-t1-r3c2 = 7 563.2 m/s
re-s2-t1-r3c3 = sqrt(3.986004415e14 * (2 / 6 778 136.3 - 1 / 6 598 136.3))
re-s2-t1-r4c1 = 反向速度增量
re-s2-t1-r4c2 = 105.3 m/s
re-s2-t1-r4c3 = 7 668.6 - 7 563.2
re-s2-p2 = 表里两个常数就是引擎自己的：EARTH_GM 3.986004415e14 m^3/s^2，以及赤道半径 6 378 136.3 m，后者同时是阻力路径从位置矢量长度里减掉的高度基准。
re-s2-p3 = cosmos_rocket_burn_step 是规划孪生：只返回新质量和速度增量，不写任何刚体，表里最后一行就是先这样算出来的。cosmos_apply_body_burn 是执行孪生：它自己读刚体质量，输入相同，然后把新质量和新速度写回刚体。
re-s3-title = 密度：高空查表，低空分层
re-s3-p1 = space_standard_atmosphere_density 是地球模型：84 852 m 位势高度以下是八层解析式，86 km 到 1000 km 用标准自己的密度表，再往上是一段写明的外推。
re-s3-p2 = 位势高度不等于几何高度：H 等于 6 356 766 乘 h 再除以 6 356 766 加 h，所以 60 000 m 几何高度对应 59 439 m 位势高度，分层公式在那里求值。
re-s3-t1-h1 = 几何高度
re-s3-t1-h2 = 密度 (kg/m^3)
re-s3-t1-r1c1 = 400 km
re-s3-t1-r1c2 = 4.628e-12
re-s3-t1-r2c1 = 120 km
re-s3-t1-r2c2 = 2.222e-8
re-s3-t1-r3c1 = 86 km
re-s3-t1-r3c2 = 6.958e-6
re-s3-t1-r4c1 = 60 km
re-s3-t1-r4c2 = 3.10e-4
re-s3-t1-r5c1 = 0 m
re-s3-t1-r5c2 = 1.225
re-s3-p3 = 60 km 这一行来自分层公式：温度 270.65 - 0.0028 * 8 439 = 247.0 K，压强 66.93887 * (270.65 / 247.0)^-12.201 = 21.96 Pa，密度 21.96 / (287.053 * 247.0) = 3.10e-4 kg/m^3。
re-s3-p4 = 世界必须先指定中心天体，阻力路径才能量出高度；cosmos_world_set_atmosphere_model 则把地球剖面钉死，不再从天体名字去推断。低于 -5 000 m 或高度非有限时，密度入口返回 Bool_FALSE 且不写出参，所以调用方自己先填好出参再查标志位。
re-s4-title = 阻力、动压与热流代理
re-s4-p1 = 两个入口走同一条二次律。world_set_air_drag_law 是流体律，在雷诺数不超过阈值时多一条斯托克斯分支 3 * pi * mu * L * v；space_atmospheric_drag_acceleration 是空间律，只有二次项。cosmos 的阻力路径调用的是后者。
re-s4-p2 = 大气随行星共转：400 km 处空气速度是 7.292115e-5 * 6 778 136.3 = 494.3 m/s，所以 7 668.6 m/s 的顺行轨道看到的是 7 174.3 m/s 的相对速度，阻力沿相对速度的反方向。
re-s4-p3 = 弹道系数是质量除以阻力面积：5 982.0 / (1.3 * 12.5664) = 366.2 kg/m^2，于是二次律的减速度正好等于动压除以弹道系数，这正是 trajectory_glide_estimate 报出的 dynamic_pressure 与 drag_acceleration 那一对，而它的环境结构体里带着 ballistic_coefficient 字段。
re-s4-p4 = 60 km 处到达速度 7 963.3 相对空气变成 7 963.3 - 469.5 = 7 493.8 m/s，于是动压是 0.5 * 3.10e-4 * 7 493.8^2 = 8 704 Pa，减速度是 8 704 / 366.2 = 23.8 m/s^2。
re-s4-p5 = 热流代理取萨顿-格雷夫斯驻点热流与地球系数：1.83e-4 * sqrt(3.10e-4 / 2.0) * 7 493.8^3 = 9.59e5 W/m^2，也就是 0.96 MW/m^2。
re-s4-p6 = mps-formula 里这个热流叫 sutton_graves_heat_rate，逐步版本是 reentry_heat_step 与 reentry_state_step，但三者都没有 C 入口，所以宿主自己算这一行并只留下打印：热流不进入积分状态。
re-s5-title = 着陆制动
re-s5-p1 = 海平面终端速度是 sqrt(2 * 9.80665 * 366.2 / 1.225) = 76.6 m/s，最后一脚制动要消掉的正是它。
re-s5-p2 = 悬停刹车按当前状态而不是按时钟定推力：200 m 触发时所需加速度是 76.6^2 / (2 * 200) + 9.80665 = 24.5 m/s^2，对应的质量流量是 5 982.0 * 24.5 / (300 * 9.80665) = 49.8 kg/s。
re-s5-p3 = 因为指令每一步重算，多出来的阻力只会让飞行器早停一点，律随即要得更少，制动仍然收在基准面上，剩下的只是 0.5 s 一步的残差；换成固定计时器就会冲过头或者在高处提前关车。
re-s6-title = 完整的下降程序
re-s6-p1 = 上面所有内容就是一个 C 文件，链接带这两份头文件的 cdylib 即可；宿主自己只算监视行和油门，因为密度、阻力、引力与制动全是引擎调用。
re-s6-p2 = 打印出来的峰值会落在上面 60 km 估计的 8.70 kPa 与 0.96 MW/m^2 附近而不是正好相等，因为返回舱到那里时阻力已经带走了一部分速度；最后一行落在基准面上，速度只剩一步的残差。
rp-tag = 实战教程 · 绳索
rp-title = 绳索：钉住两端、悬挂载荷与木板桥
rp-desc = 用粒子与距离约束搭出一条绳索，钉住两端，在中间挂上载荷，测量垂度与反映拉力的应变，最后得到一座可走人的木板桥。
rp-intro = 绳索是最小的、仍然算结构的软体：一排粒子、相邻粒子之间的距离约束，以及钉住的两端。本页手工搭出一条绳，选定求解器，加入弯曲与自碰撞，通过边的读回测量垂度与拉力，最后得到一座由两条下垂缆绳承托的木板桥。
rp-s1-title = 1 · 粒子、质量与钉住标志
rp-s1-p1 = 粒子是一个点质量：位置、速度与逆质量。softBodyAddParticle 返回新的粒子序号，失败返回 -1；mass 参数只有一个条件：自由粒子必须得到有限且大于零的质量，下面说的钉住粒子是例外。
rp-s1-p2 = 钉住是粒子自身的属性，不是额外的关节：pinned 传 1，粒子就成为一个无限质量的锚点，它的 mass 参数会被忽略，也不做校验。这条绳钉住第一个和最后一个粒子，中间的粒子全部自由。
rp-s1-p3 = 软体自带重力：softBodyCreate 接收加速度向量，世界的统一重力不会作用到软体上，创建时给的向量就是这条绳所受的重力。用 softBodyBuildRope 建出的软体重力为零，需要再调用 softBodySetGravity。
rp-s1-p4 = 一次调用就能建好的版本是 softBodyBuildRope：在一条均匀的直线跨距上放 n 个粒子，相邻粒子之间加距离约束，可选 pin_start 与 pin_end、闭环与弯曲边，并把软体切到 XPBD。它就是本页手工搭建的同一套构造，区别是静止形状为直线，且所有自由粒子质量相同。
rp-s2-title = 2 · 求解器与唯一的一步
rp-s2-p1 = 新建的软体默认在 MassSpring 模式，距离约束属于 XPBD 路径：添加之前先用 softBodyConfigureSolver 把模式设为 1。iterations 是每步的投影轮数，必须大于零；compliance 是软体的默认柔度，必须是有限且不小于零的值。
rp-s2-th1 = 选择
rp-s2-th2 = 含义
rp-s2-r1c1 = MassSpring，模式 0
rp-s2-r1c2 = 默认模式。边是用 softBodyAddSpring 添加的胡克弹簧，参数是刚度与阻尼。
rp-s2-r2c1 = XPBD，模式 1
rp-s2-r2c2 = 边是用 softBodyAddDistanceConstraint 添加的距离约束，每条边自带 compliance；位置投影在高刚度下仍然稳定，而同样的刚度用弹簧会需要小得多的时间步。
rp-s2-r3c1 = 步进
rp-s2-r3c2 = 每步只有一次求解，由 worldStep 对世界里的每个软体执行。softBodyStepMassSpring 与 softBodyStepImplicit 是保留入口，调用会返回错误码 5。
rp-s2-p2 = 模式是软体状态的一部分，改起来很便宜：在添加边之前设好，因为距离约束属于 XPBD 路径，默认的迭代轮数与柔度就存在软体上。之后的求解不是逐软体进行的：world_step 对世界里的每个软体跑同一套软体求解。
rp-s2-p3 = 步进本身是对整个世界的一次调用，dt 必须大于零且不超过一秒；越界的步会被拒绝，原因写在 abiLastErrorCode 里。软体的自身重力也在同一次求解里生效。
rp-s3-title = 3 · 边与弯曲
rp-s3-p1 = 距离约束连接两个粒子，并在添加的那一刻用它们的距离记下静止长度，所以摆放的形状就是静止形状：十六段摆成直线，绳就是直的；在刚性边下它像一根杆，而不是一条下垂的曲线。
rp-s3-p2 = 弯曲不是新的元素。softBodyAddBending 在三个相邻粒子外侧两个之间加一条距离约束，静止长度取当前间距、compliance 为 0，同一次求解就会抵抗折叠。要让折痕更软，用 softBodySetDistanceConstraintCompliance 按插入序号修改那条约束。
rp-s3-p3 = 约束序号就是插入顺序。段边先加，每对一条，所以第一条弯曲边的序号是 NODES 减 1；循环里按 NODES 减 1 加 i 修改每条弯曲边。这个设置接口改的是那条边而不是整个软体，所以不同边可以有不同软度。
rp-s3-p4 = compliance 为 0 表示不可伸长。取一个小正数，边才能被拉伸，垂度和应变读数才有可能出现；所以这里的段边取一个小值，弯曲边取更大的值。
rp-s4-title = 4 · 载荷，以及垂度与拉力的读回
rp-s4-p1 = 本场景的载荷就是一个节点上的质量：粒子的质量在创建时固定，被钉住的粒子又会忽略它，所以要在添加粒子时选定这个重节点。中间的节点承担载荷，绳的两半分担它。
rp-s4-p2 = 垂度是量出来的，不是存下来的：读回粒子位置，取最低点与两个固定端的高度比较。softBodyReadParticles 返回粒子总数而不是实际写入的条数，所以先用空指针和容量 0 探一次总数，再按总数分配缓冲区。
rp-s4-p3 = 拉力以应变的形式发布。softBodyReadStress 为每条边写一个值，顺序与 softBodyReadEdges 相同：先是全部弹簧，再是按插入顺序的距离约束，弯曲边也在其中。这个值是当前长度减静止长度再除以静止长度：正数表示被拉长、绷紧，零表示正好在静止长度，负数表示被压缩。
rp-s4-p4 = 对线性边来说，应变与拉力成正比，符号区分绷紧与松弛。XPBD 边没有以牛顿为单位的力读回；每个粒子的净弹簧力是 MassSpring 的读回（softBodyReadSpringForces），所以在这条绳上，应变就是拉力的信号。
rp-s5-title = 5 · 自碰撞与半径
rp-s5-p1 = 自碰撞把每个自由粒子看成给定半径的球：两个粒子中心距离小于两倍半径时沿连线被推开，但已经由距离约束相连的一对除外，所以结构上的邻居不会被当成接触。被钉住的粒子不参与。
rp-s5-p2 = 粗相用均匀空间哈希，投影在两种求解路径里都按轮执行。radius 必须大于零，stiffness 是排斥约束的柔度，0 表示硬；参数非法时返回 false，并保持自碰撞关闭。
rp-s5-p3 = 半径要按间距来定。在带弯曲边的绳上，没有被边直接相连的最近一对相隔三个粒子，所以两倍半径要小于这个距离；半径再大，空载的绳也会被自己推开。摩擦是第二次调用，必须在自碰撞之后，mu 从零到一；softBodyClearSelfCollision 会把整套设置清掉。
rp-s6-title = 6 · 完整场景：木板桥
rp-s6-p1 = 这座桥就是把同一套零件用两次：两条缆绳跨过缺口，各自两端钉住，并且在添加边之前先摆出垂度，所以静止形状本身就是一条曲线。桥面的重量以粒子质量的形式分摊到自由节点上，每个节点都参与同一次求解。
rp-s6-p2 = 每块木板是一个带盒形碰撞体的运动学刚体。每步把缆绳的读回位姿复制给它，桥面才会跟着垂度走：木板是真正的碰撞体，角色控制器或动态刚体可以站在上面，但运动学木板不会把自己的重量反推给缆绳。桥面的重量要放在节点质量里，那才是进入求解的通道。
rp-s6-p3 = 最后的报告会打印垂度与最大的边应变。把桥面质量减半再跑一次，两个数都会变化：垂度跟随质量与载荷路径，而应变是这个 ABI 对 XPBD 边发布的唯一拉力信号。
nav-tutorial-filters = 碰撞过滤
nav-tutorial-ragdoll = 布娃娃
nav-tutorial-rope = 绳索与锚点
nav-tutorial-granular = 颗粒碎屑
nav-tutorial-city = 城市灾害沙盘
nav-tutorial-reentry = 再入与着陆
nav-tutorial-perturbations = 轨道摄动

ccd-tag = 实战教程 · CCD
ccd-title = CCD 与高速弹丸
ccd-desc = 一颗 900 m/s 的弹丸、一道 20 mm 的墙，以及阻止弹丸在两步之间穿过墙的两个开关。
ccd-intro = 本章沿着 C ABI 的连续碰撞检测入口与它们在 Java 侧的名字走一遍：把刚体变成弹丸的逐体标志、为扫掠付账的世界参数，以及花掉这笔预算的步进入口。第一节算清楚漏掉一道墙的算术，中间几节打开 CCD 并测量代价，最后一节以完整的弹丸对薄墙场景收尾。
ccd-s1-title = 1. 一步、一道墙、一个采样点
ccd-s1-p1 = 设定是一颗 900 m/s 的弹丸和一道 0.02 m 厚的墙，世界按 1/60 s 步进。按游戏的标准这组数字都算不上极端：速度是一发步枪弹，墙是一层薄钢板，步长就是普通的帧长。
ccd-s1-p2 = 如果求解器保持这个速度，弹丸一步会走过 900 除以 60，也就是 15 m。墙厚 0.02 m，所以一步跨过 750 个墙厚。以 900 m/s 穿过一道墙只需 0.02 除以 900，即 22.2 微秒。
ccd-s1-p3 = 求解器不会保持这个速度：速度上限会把刚体压到 400 m/s，所以一步 1/60 s 最多积分 400 除以 60，即 6.667 m。这仍然是 333 个墙厚，所以没有 CCD 时，无论按哪个数，墙都会在一步之内被跨过，步结束时弹丸已在墙的另一侧。
ccd-s1-p4 = 离散窄相只看步首的位姿和步尾的位姿。两个位姿都在墙外，于是不会生成碰撞对，不会求解接触，墙从未被采样。隧穿不是小小的数值误差，而是一整次交互被这一帧完全漏掉。
ccd-s2-title = 2. 两个开关
ccd-s2-p1 = CCD 有两个相互独立的开关，它们不是同一个东西。世界参数 ccd_substeps 是预算：只要它非零，每个高速动态刚体本来就会扫掠固定碰撞体。逐体标志把该刚体升级为弹丸，连运动学目标和动态目标也一起扫。固定墙只靠预算就够，移动目标还需要这个标志。
ccd-s2-th1 = 入口
ccd-s2-th2 = 作用
ccd-s2-r1c2 = 把某个刚体标记为弹丸：扫掠除了固定几何，也覆盖运动学和动态目标。世界为空或句柄已失效时返回 false，原因留在错误槽里。
ccd-s2-r2c2 = 同一个调用的字节返回版 C 入口。成功返回 1，失败返回 0；JNI 包装已经发布了 Java 布尔形式，所以 Java 里用 rigidBodyEnableCcd。
ccd-s2-r3c2 = 读取刚体上实际保存的标志，所以专用入口和通用属性通道写入的值都能反映出来。开启时返回 1；0 表示关闭或查询失败，错误槽能区分两者。
ccd-s2-r4c2 = 一次写入时间步、求解器迭代次数和 CCD 预算。时间步必须大于零且不超过 1 s，迭代次数 1 到 255，预算 0 到 255；预算为 0 会关掉所有 CCD 扫掠。
ccd-s2-r5c2 = 世界级开关。二进制参数只接受 0 和 1；enable_ccd 为 0 时还会把有效预算清零，并清掉每个现有刚体的标志。为 1 时每个现有刚体都变成弹丸；之后插入的刚体保持构建时的状态，直到再次调用。
ccd-s2-p2 = 通用属性通道也能改同一个标志：RIGID_BODY_PARAM_ENABLE_CCD 是 rigid_body_set_param 的属性号 0。JNI 侧没有为它发布包装，所以 Java 里用 rigidBodyEnableCcd 和 rigidBodyGetCcdEnabled。
ccd-s2-p3 = worldSetIntegrationParameters 除了预算也会写入 dt，但每次 worldStep 都会用调用参数覆盖 dt，所以真正保留下来的是子步预算。仍然建议传相同的步长，让两个调用对时间步保持一致。
ccd-s3-title = 3. 在步进里花掉预算
ccd-s3-p1 = ccd_substeps 是一步之内允许切分出的碰撞区间数，取值范围 0 到 255，新世界默认是 4。零不表示不做子步，而是关掉所有 CCD 扫掠，包括高速动态刚体对固定碰撞体的自动扫掠。区间数大于 1 时，步进会先找到最早的碰撞，再把当前区间缩短到该碰撞处重新求解。
ccd-s3-p2 = 这个钳制只改位姿。CCD 阶段把位姿写到碰撞时刻，速度保持原样，因此下一步仍以入射速度开始，剩余运动交给求解器的推测接触处理。
ccd-s3-p3 = worldApplyRuntimeSettings 是粗暴的开关：为 1 时每个现有刚体都变成弹丸，之后插入的刚体保持构建时的状态，直到再次调用；为 0 时清掉所有标志并把有效预算清零。相反，把 ccd_substeps 降到 0 会保留逐体标志，所以之后把预算调回来，原来的弹丸仍然有扫掠。全局开关用世界调用，单个弹丸用逐体调用加预算。
ccd-s4-title = 4. 扫掠的代价
ccd-s4-p1 = 要在场景上测，而不是背一个常数。把同一颗弹丸和同一道墙建两遍，一遍用四个子步加弹丸标志，一遍把预算设为零，两边都只给 worldStep 计时。每帧把这一发重新摆好可以让每一步都相同，而且复位不计时，所以差值来自 CCD 的工作和它产生的接触，而不是飞行距离。
ccd-s4-p2 = 真正要看的是两个平均值之差，它随高速刚体的数量和路径附近的碰撞体数量增长，而不只随 ccd_substeps 增长。一颗弹丸对一道墙用 4 个子步很便宜；同样的子步数放到一百颗穿过密集场景的弹丸上就不便宜。多跑几轮再比较中位数，不要凭一次结果下结论。
ccd-s4-p3 = 内部拆分也能读：worldGetPipelineTimings 写出七个值，第六个是 CCD 阶段。JNI 清单没有转发 profiler 特性，所以默认构建的库里这七个值恒为零；除非核心是用 profiler 构建的，否则用上面的墙钟计时。
ccd-s5-title = 5. CCD 不解决什么
ccd-s5-p1 = CCD 是给动态刚体用的运动钳制，不是万能的修补。有四类情况在它之外，而它们的症状相同：某个东西穿过了另一个东西。
ccd-s5-li1 = 极端速度下的极薄几何。扫掠是按世界的允许线性误差来做的接触测试，在单位尺度下是 0.005 m，预算最多 255 个区间。网格类碰撞体永远不会作为运动形状被扫掠，只能作为目标；远低于这个误差的几何也低于求解器实际工作的分辨率。让弹丸保持凸形，墙厚保持在 0.02 m 或以上。
ccd-s5-li2 = 传感器。传感器永远不会挡住弹丸。只要任一碰撞体启用了碰撞事件，而且步首与钳制后的步尾位姿都不重叠，扫掠会把这次穿越记录成一对 Started 和 Stopped 相交事件，弹丸继续运动。传感器永远不会产生接触力事件。
ccd-s5-li3 = 查询。两步之间回答的查询读取的是步进留下的位姿，不会重放扫掠路径。区域查询找不回已经越出查询盒的弹丸；射线投射是它自己的测试，有自己的范围，不是一次 CCD 扫掠。
ccd-s5-li4 = 瞬移。设置平移会让刚体在没有扫掠的情况下移动；只有求解器积分出来的运动才是连续的。重生或运动学快照仍然可以把刚体放到墙的另一侧。
ccd-s5-p2 = 对这个场景来说，安全配置很窄：凸形弹丸、0.02 m 的墙、四个子步；如果传感器需要感知这一发，就打开碰撞事件。做到这些之后，读数就是证据：有预算时 x 停在墙前，没有预算时落在墙后。
ccd-s6-title = 6. 完整场景
ccd-s6-p1 = 完整场景建出弹丸和墙，把预算设为四并打开弹丸标志，打一发，然后把同一发复位、把预算设为零再打一发。两个位置都用 rigidBodyGetTranslationOut 读回；墙面在 x = 3.99，所以第一行应落在该数的近侧，第二行落在远侧。
ccd-s6-p2 = 打印出来的两个 x 就是全部结果：有 CCD 时停在 3.99 之前，没有时越过它。如果第一个没有停在之前，是预算没有生效；如果第二个没有越过，要么这一发没有速度，要么墙不在场景放的位置。
hd-tag = 实战教程 · 冰雹损伤
hd-title = 冰雹损伤统计：冰雹单元下的一排板材
hd-desc = 四块断裂网格板材上方的冰雹单元；逐板损伤、阈值断裂、按时间平均的损伤比值，以及交给 DEM 颗粒体的细小碎片。
hd-intro = 本章把冰雹源变成一个可测量的损伤实验。一个 disasterAddHail 单元罩住一排四块断裂网格板材；fractureMeshBodyEnableImpactDamage 让 worldStep 累加每块板材与地面交换的求解器接触冲量；fractureMeshBodyGetImpactDamage 把这份账读回；损伤与阈值的比值就是板材的损伤状态。冰雹的质量、终端速度与冲量来自 mps-formula 的 hail_mass、hail_terminal_velocity 和 hail_impulse，累加的形状与材料章的 Miner 法则一样是线性的。板材断裂时，fractureMeshBodyLinkGranularDebris 把细小的 Voronoi 碎片送进 DEM 颗粒体。
hd-s1-title = 1. 板材与冰雹单元
hd-s1-p1 = 这一排是四块 2 米乘 3 米、厚 8 厘米的玻璃板，平放在静态地面之上。每块板都是一个断裂网格刚体，由 12 乘 18 个 Voronoi 种子切开，所以初始是带一个长方体碰撞体的单个刚体，同时携带 216 个碎片备用。世界以零重力创建：这样账本里唯一的接触冲量就是地面必须抵消的冰雹载荷，而不是板材自身的重量。
hd-s1-p2 = fractureMeshBodyEnableImpactDamage 接收每块板自己的 scale 与 threshold。scale 把每一牛顿秒的求解器接触冲量换算成损伤，threshold 是刚体断裂时的损伤值。本场景取每牛顿秒 0.0001 的损伤和 1.0 的阈值，因此 10000 牛顿秒的接触冲量耗尽一块板。头文件里的入口名是 enable 而不是 set：这对参数一次装入，再次开启会覆盖它们；没有关闭入口，文档给出的中和办法是把阈值设得很大。
hd-s1-p3 = disasterAddHail 最后注册。7.5 米的半径罩住整排，100 的 intensity 是每秒每平方米参考面积的期望撞击数，0.03 米的冰雹半径就是 6 厘米的冰雹。传给 disasterApplyForces 的参考面积是 6.0 平方米，即一块板的顶面，所以每块板的期望计数相同：在 1/60 秒的步长下每帧 10 次撞击。
hd-s2-title = 2. 一颗冰雹携带什么
hd-s2-p1 = 冰雹路径不接收调用方给出的冰雹速度。对每一颗冰雹，它按 917 kg/m3 的冰密度算质量，按固定 0.47 阻力系数的二次阻力算终端速度，再以质量乘该速度算冲量。空气密度就是传给 disasterApplyForces 的值，所以海平面的 1.225 kg/m3 给出表中的数字。
hd-s2-t-h1 = 量
hd-s2-t-h2 = 由公式得到的值
hd-s2-t-r1c1 = 冰雹半径
hd-s2-t-r1c2 = 0.03 米，即 6 厘米的冰雹
hd-s2-t-r2c1 = 冰雹质量
hd-s2-t-r2c2 = 0.1037 千克，由三分之四 pi 乘半径立方再乘 917 kg/m3 得到
hd-s2-t-r3c1 = 终端速度
hd-s2-t-r3c2 = 35.35 m/s，由 8 乘冰密度乘 g 乘半径，除以 3 乘空气密度乘 0.47，再开平方得到
hd-s2-t-r4c1 = 单颗冲量
hd-s2-t-r4c2 = 3.666 牛·秒，质量乘终端速度
hd-s2-t-r5c1 = 单颗能量
hd-s2-t-r5c2 = 64.8 焦，二分之一质量乘速度平方
hd-s2-t-r6c1 = 每块板每帧期望撞击数
hd-s2-t-r6c2 = 10，即 intensity 乘 6 平方米再乘 1/60 秒
hd-s2-t-r7c1 = 每帧损伤
hd-s2-t-r7c2 = 0.00367，即期望冲量 36.66 牛·秒乘 0.0001 的 scale
hd-s2-t-r8c1 = 到达阈值所需帧数
hd-s2-t-r8c2 = 期望计数下 273 帧，约 4.6 秒冰雹
hd-s2-p2 = 一次撞击传递 3.67 牛顿秒。横向抖动在每个水平方向最多为冲量的 15%，竖直分量朝下，所以平放的板材几乎吃到全部动量。每颗冰雹的动能是 64.8 焦；由于所有冰雹半径相同，每次撞击的能量与冲量都相同，能量正好是冲量乘终端速度的一半。
hd-s2-p3 = 终端速度用的是公式里的标准重力，不是世界的重力：把世界重力设为零只移走重量项，不会让冰雹变慢。冰雹路径内部固定用 0.47 的阻力系数，disasterApplyForces 的 drag_coefficient 只作用于风阻。空气密度取 0 时同样回落到海平面的 1.225 kg/m3。
hd-s3-title = 3. 账本与读回
hd-s3-p1 = 累加器在 worldStep 内部运行，此时求解器已经写完这一步的接触冲量。对每一个接触对，只要它的碰撞体属于已开启且尚未断裂的断裂网格刚体，该接触对的总冲量大小就乘上这块板的 scale 加一次。同一接触对里的两个网格刚体都会累加；自接触只算一次。进入账本的只有大小，载荷方向被丢掉，所以账本是一个标量。
hd-s3-p2 = fractureMeshBodyGetImpactDamage 写出一个 f64 并返回 true；读取始终允许，包括刚体断裂之后，此时值停在触发时的水平。fractureMeshBodyIsFractured 单独回答状态，两者配合，宿主才能区分刚刚越过阈值的板和还没越过的板。
hd-s3-p3 = 不接触任何东西的板材一点损伤都不累加，无论落上多少冰雹。冰雹力走的是力管线，只有当板材把它作为接触冲量传出去时才变成损伤。这就是场景把板材平放在地面上的原因，也是零重力世界让账本干净的原因：板材必须在接触中，而关掉重力后地面反力就只剩冰雹载荷。
hd-s3-p4 = 损伤值不会在阈值处被夹住。一帧加入的量可能超过剩余余量，存下来的就是累加到达的值；因此之后读出的比值可能略高于 1.0。断裂标志才是权威状态。disasterApplyForces 的两个计数按成因分开：out_body_count 统计吃到风力的刚体，在只有冰雹的世界里为零；out_impact_count 统计所有刚体、所有单元在这一帧的冰雹冲量，第一块板断裂前期望计数下每帧四十次。
hd-s4-title = 4. 按时间聚合整排
hd-s4-p1 = 每块板的比值是损伤除以阈值。按本场景的 scale 与期望计数，断裂前比值每帧上升约 0.0037，每秒约 0.22，之后冻结在触发值。对四块板的比值取平均就得到整排的一个数；用 fractureMeshBodyIsFractured 计数就得到已经失去的板数。
hd-s4-p2 = 累加器与材料章的 Miner 法则形状相同：每个事件一项，累加成一个 1.0 即失效的归一化总量。Miner 法则里的一项是循环比 n 除以 N；这里是接触冲量乘调用方给的 scale。累加器不读取冰雹动能，但决定能量和冲量的都是同一个冰雹质量与终端速度，所以每牛顿秒对应的能量固定为终端速度的一半，即 17.67 m/s。
hd-s4-p3 = 统计要在 worldStep 之后读，绝不能在之前：这一帧的冲量由步进写入，之后计数与损伤才描述同一帧。第一块板断裂后，它的 id 仍然回答读回，但损伤不再移动；随着其余板材断裂，整排的平均值饱和。
hd-s5-title = 5. 从碎片到颗粒
hd-s5-p1 = 断裂把板材换成它的碎片刚体。没有碎片链接时，每个碎片都是刚体。fractureMeshBodyLinkGranularDebris 指定一个颗粒体和一个以米为单位的尺寸阈值；触发时，最大半边长小于该阈值的每个碎片会变成位于碎片世界中心、带源刚体线速度的一颗 DEM 颗粒，较大的碎片保持为刚体。
hd-s5-p2 = 这次切分出的 216 个格子边长约 17 厘米，最大半边长约 0.083 米。因此 0.12 米的阈值会把它们全部送进颗粒体，softGranularParticleCount 会显示数量的跳变。颗粒质量与半径由调用方选择，这里是 0.0005 千克和 0.02 米，并不从碎片体积推导。
hd-s5-p3 = 链接在触发时检查，而不是在链接时检查：如果颗粒体在板材断裂前就被销毁，生成会静默回退为刚性碎片，不报错。把 Java 的颗粒 id 传成 -1 就解除链接，其余参数随之被忽略。要在冰雹开始前给每块板接好链接，因为已经断裂的板无法再改路由。
hd-s6-title = 6. 完整的损伤场景
hd-s6-p1 = 一个完整程序：零重力世界、地面、DEM 颗粒体、四块开启冲击损伤并接好碎片链接的 Voronoi 板材、一个冰雹单元、600 步 1/60 秒，以及每秒一行统计。板材由累加器打断，而不是手动触发。
hd-s6-p2 = 期望的断裂在 4.6 秒附近；确切帧会随确定性的 splitmix64 计数移动，打印行给出实测帧。提高 intensity 或 scale 会更早断裂，降低阈值，或者增大冰雹半径让每次撞击更重；账本算法不变。
ju-tag = // 教程 · 木星引力弹弓
ju-title = 木星引力弹弓：一次日心飞掠
ju-desc = 一次完整的 mps-cosmos 日心飞掠：太阳以点源提供引力场，木星作为会移动的引力源放在 5.2 AU 的圆轨道上，探测器带着霍曼转移给出的 v_inf 掠过木星，再由两次围栏穿越读回相对速度、偏转角与日心速度的变化，并与公式层的解析值逐项对照。
ju-intro = 本章让一颗探测器在日心坐标里掠过木星，并让每个数字都有出处：先在公式层把转移、碰撞参数、偏转角与能量增益算成解析值，再建一个以太阳为中心的世界，把木星放在 5.2 AU 上让它会动，最后在 20 亿米的围栏上读回相对速度、偏转角与日心速度，逐个与解析值相减。最后一节是完整程序。
ju-s1-title = 1. 日心几何与解析预算
ju-s1-p1 = 预算是一段 Rust，因为公式层住在 mps-formula 里：hohmann_transfer 给出从 1 AU 到 5.2 AU 的两次点火与转移时间，kepler_period 给出木星周期与出发相位，hill_sphere_radius 给出木星引力压过太阳潮汐的范围。5.2 AU 不是编的：表中木星唯一的轨道信息是 solar_pressure_constant 里的除数 5.2，乘以 AU 得到 7.779089e11 m。
ju-s1-p2 = 代入 r1 = 1.495978707e11 m、r2 = 7.779089e11 m、mu = 1.3271244004193938e20 m^3/s^2，得到木星圆轨道速度 13 061.45 m/s、出发点火 8 791.02 m/s、到达速度 7 418.41 m/s、相对速度 v_inf = 5 643.05 m/s，也就是木星圆轨道速度减到达速度，等于霍曼预算的 delta_v2；转移时间 86 124 103.5 s = 996.807 d = 2.7291 年，木星周期 374 211 547.4 s = 11.8580 年，出发相位 97.147 度，Hill 半径 5.3108e10 m，木星质量 1.89812e27 kg。这些都是解析值。
ju-s1-p3 = 交会只由一个瞄准半径决定：最近距离取 1.0e8 m，即 1.3988 个木星赤道半径、1.4958 个极半径；双曲线偏心率 e = 1 + r_p v_inf^2 / mu_J = 1.025136，偏转角 delta = 2 asin(1 / e) = 154.5717 度，碰撞参数 b = r_p sqrt(1 + 2 mu_J / (r_p v_inf^2)) = 8.9759e8 m，近木点速度 sqrt(v_inf^2 + 2 mu_J / r_p) = 50 651.50 m/s，最大速度改变 2 v_inf sin(delta / 2) = 11 009.36 m/s。
ju-s1-p4 = 日心速度的变化是木星的 13 061.45 m/s 与偏转后的相对速度相加：飞掠前 7 418.41 m/s，飞掠后 18 318.77 m/s，增益 10 900.37 m/s；比动能从 -1.4309e8 J/kg 升到 -2.8128e6 J/kg，一次飞掠给 1 000 kg 的探测器 1.4027e11 J，新轨道半长轴 2.3591e13 m，即 157.694 AU。围栏上是另一组数：2.0e9 m 处相对速度 12 590.89 m/s，是 v_inf 的 2.231222 倍，偏转角 145.7028 度，日心速度 1 098.20 到 24 786.49 m/s，围栏增益 23 688.29 m/s。两组都是解析值，差别全在势阱里。
ju-s2-title = 2. 世界：太阳在中心，木星是会动的源
ju-s2-p1 = C 宿主无法同时包含两个已发布的头文件：rigid_body.h 与 cosmos.h 各自定义 struct Bool，而只有 struct Vec3 带包含守卫，所以下面的程序只包含 cosmos.h，公式层改由上面的 Rust 段展示。公式层仍能从这里到达：cosmos_hohmann_departure_velocity 内部运行 hohmann_transfer 并把它给出的速度沿原方向加上 delta_v1，cosmos_mean_motion 返回 n = sqrt(gm / a^3)，cosmos_hill_radius_for 调用 hill_sphere_radius。
ju-s2-p2 = 这一段打印的预算必须与 Rust 段相同：出发点火 8 791.02 m/s、木星 13 061.45 m/s、到达 7 418.41 m/s、v_inf 5 643.05 m/s、转移时间 86 124 103.5 s、出发相位 97.147 度，接着是 e = 1.025136、偏转角 154.5717 度、碰撞参数 8.9759e8 m、近木点速度 50 651.50 m/s、最大增益 11 009.36 m/s、离开速度 18 318.77 m/s。两者只有一处不同：Rust 段从 delta_v2 得到 v_inf，C 段用活力公式直接算到达速度，两条路在打印位数上一致。
ju-s2-p3 = 世界只有三件东西：set_central_body 指定太阳，供诊断与 Hill 半径使用；add_celestial 以 0 阶注册太阳引力场，太阳就在原点，所以这个锚点是对的；两个天体通过 insert_body_as_gravity_source 插入。木星必须会动：它被放在 5.2 AU、以 13 061.45 m/s 的圆轨道速度运动、质量取 JUPITER_GM / G = 1.89812e27 kg，于是 gm_from_mass 收回的正是表中的 GM。cosmos_hill_radius_for 返回 5.3108e10 m，与上面用 hill_sphere_radius 算出的数字相同。
ju-s2-note = add_celestial 的 6 号不是木星的入口：天体源注册时位置是原点，而没有任何 cosmos 入口能移动天体源，于是木星的 GM 会压在太阳上，探测器感受到的是一颗坐在太阳位置上的木星。会动的引力在这里只有一种写法：把行星本身作为 n-body 源插入。
ju-s3-title = 3. 瞄准：碰撞参数与最近距离
ju-s3-p1 = 瞄准就是把碰撞参数交给转移：探测器必须在离木星 8.9759e8 m 的地方、以 v_inf = 5 643.05 m/s 的相对速度斜着进来，最近距离才会落在 1.0e8 m。围栏上不能直接放这条渐近线：在 2.0e9 m 处相对速度已经是 12 590.89 m/s，势阱贡献了 2 mu_J / r 这一项，偏转也已完成 4.4345 度，围栏两侧的相对速度夹角因此是 145.7028 度，而不是渐近线的 154.5717 度。
ju-s3-p2 = 围栏状态是双曲线上的一点，不是渐近线上的一点：探测器在真近点角 -151.2476 度处进入，于是位置在 106.0383 度、速度在 -85.5655 度，两个都不在坐标轴上。这段算术只做一次旋转：把渐近线转到 -y，其余角度全部由 e、真近点角和飞掠角推出来。
ju-s3-p3 = 插入的初值因此是位置 (7.773564e11, 1.922154e9) m、速度 (973.51, 508.25) m/s，日心速度只有 1 098.20 m/s：围栏上的探测器还在木星势阱的顶部。太阳的潮汐沿这一段是 1.1277e-6 m/s^2，飞过 236 178.5 s 后是 3.1451e4 m 的偏差，只有碰撞参数的 3.5e-5，所以两条弧线的最近距离仍在 1.0e8 m 附近。
ju-s4-title = 4. 飞掠与读回
ju-s4-p1 = 循环只做三件事：步进、读取探测器与木星的位置与速度、组成相对矢量。围栏进来时记下相对速度、日心速度与两者的方向，最近距离一路取小，围栏出去时再记一次并停下。围栏到围栏的飞行时间由双曲开普勒方程给出：236 178.5 s，即 23 618 步 10 s；近木点附近的时标 r_p / v_p = 1 974.3 s，即 197 步，所以 10 s 的上限在这里够用。
ju-s4-p2 = 读回要落在三个解析值上：两次围栏的相对速度都必须是 12 590.89 m/s，这一项由 2 mu_J / r 决定，也因此 v_inf 两次都还原成 5 643.05 m/s；两次相对速度的夹角必须是 145.7028 度；日心速度必须是 1 098.20 到 24 786.49 m/s，增益 23 688.29 m/s。cosmos_eccentricity_vector 还把测得的相对状态变回偏心率矢量：模长 1.025136，指向 -102.7141 度的近木点方向，与瞄准完全一致。
ju-s4-p3 = 渐近值不是状态而是极限：同一组公式把围栏推到无穷远，偏转角变成 154.5717 度、增益变成 10 900.37 m/s。程序把两组数都打印出来，因为它们回答两个不同的问题：围栏上的数说明积分器与模型是否一致，无穷远处的数说明这次飞掠到底买到了多少速度。
ju-s5-title = 5. 积分器守恒什么、不守恒什么
ju-s5-p1 = 木星在这里是单极子。insert_body_as_gravity_source 注册的 n-body 源是纯质点，加速度是 a = G M r / r^3，所以表中的 J2 = 1.4736e-2 与 J4 不参与：在 1.4 个赤道半径处 J2 项是单极子的 1.1298e-2，缺的就是这个量级的东西。读回对照的是同一套模型，所以这个差别不会伪装成误差。
ju-s5-p2 = 能量不守恒，而且不该守恒。积分器是 2 = Yoshida4，三阶复合蛙跳、四阶精度，对保守力每步的能量误差约 1e-14，长期是有界振荡而不是漂移；但探测器的日心比动能必须变，一次飞掠就是 1.4027e8 J/kg，这正是整个过程的目的。围栏上的读数更大，那是 24 786.49 的平方减去 1 098.20 的平方的一半，因为两端都还在势阱里。
ju-s5-p3 = 动量只按对交换。两个天体都注册成了引力源，所以它们之间的力严格等大反向，探测器的 GM 只有 6.6743e-8 m^3/s^2，对木星的影响可以忽略，但账是对的；太阳的引力是外力，作用在两者上的值不同，差值被固定的太阳吸收。程序因此不打印动量守恒，而是打印真正守得住的那一个量。
ju-s5-p4 = 绕太阳的角动量守恒：太阳的引力是中心力，两者之间的力是内力，合计力矩为零，而辛积分器对旋转对称的力场把它保持到舍入误差。程序打印两个围栏上的 L_pair，它是同一个数；同一次打印里的 L_probe 完全不同，全部变化都发生在围栏之间。
ju-s5-p5 = 模型没有做的事也该列清楚：太阳固定不动，所以它不收回反作用；木星是质点，所以没有扁率；10 s 是 ABI 的上限，而木星附近的强场段只有 197 步；扰动从未打开，所以没有阻力也没有光压。这四条都不会让读回失效，但每一条都是读回与真值之间的一层。
ju-s6-title = 6. 完整程序
ju-s6-p1 = 完整程序就是四段按顺序连起来，变量声明也按这个顺序生效：预算与木星参数、瞄准与插入、飞掠循环与读回、角动量检查。它只包含 cosmos.h，在成功路径上销毁世界，并在第一个失败的检查处返回 1。
ju-s6-p2 = 两个值得做的实验：把 R_PERI 改成 2.0e8 m，偏转角会变小，碰撞参数与近木点速度会变大，增益会变小；把 R_FENCE 加大，围栏上的数字会慢慢走向渐近值，但太阳的潮汐会先开始挪动近木点。预算是解析的、不会动；动的只有测量值。
sp-tag = // 教程 · 姿态
sp-title = 自旋稳定与姿态控制
sp-desc = 给一颗 cosmos 卫星一个自旋，先放手让它自由演化以看清无扭矩刚体的行为，再用角阻尼衰减它、用角冲量踢它一脚，最后把它当作自旋稳定的观测卫星来飞：在把自旋指令化收回的同时让目标始终留在视轴上。
sp-intro = 本页使用 cosmos.h 的三个增量自旋入口 cosmos_body_set_angvel、cosmos_body_add_torque_impulse 和 cosmos_body_angvel_out，以及构建器上的角阻尼和共享内存命令环。文中每个名字都来自头文件，每个数字都由头文件给出的公式推导。
sp-s1-title = 先给它自旋，然后放手
sp-s1-p1 = cosmos_satellite_builder 接收质量和半径，导出一个标量惯量（质量乘以半径平方的五分之二），并把它用在三个机体轴上。
sp-s1-p2 = 随后 cosmos_body_set_angvel 整体替换角速度矢量，单位是弧度每秒，方向取世界轴。
sp-s1-t1-h1 = 刚体
sp-s1-t1-h2 = 惯量（kg*m^2）
sp-s1-t1-h3 = 推导
sp-s1-t1-r1c1 = 500 kg，半径 2 m
sp-s1-t1-r1c2 = 800
sp-s1-t1-r1c3 = 0.4 * 500 * 2^2
sp-s1-t1-r2c1 = 1000 kg，半径 1 m
sp-s1-t1-r2c2 = 400
sp-s1-t1-r2c3 = 0.4 * 1000 * 1^2
sp-s1-t1-r3c1 = 500 kg，半径 0 m
sp-s1-t1-r3c2 = 0.001
sp-s1-t1-r3c3 = 半径 <= 0 时的回退值
sp-s1-p3 = 在 800 kg*m^2 的刚体上取 1 rad/s 的自旋，角动量就是 800 kg*m^2/s，每 6.2832 s 转一圈。
sp-s1-p4 = 默认世界里没有任何东西施加扭矩：引力以质心处的场加速度形式进入，而各类摄动扭矩（包括潮汐去旋扭矩）在刚体启用之前一直关闭。
sp-s1-p5 = 所以自旋保持为赋值入口写入的值，每一步按 exp(w dt) 绕世界轴推进姿态。
sp-s1-p6 = 各向同性张量还消掉了真实非对称卫星会出现的进动与章动：当 I 只是一个标量时，无扭矩欧拉方程 w-dot = I^-1 (L x w) 退化为零，L 始终与 w 平行。
sp-s1-p7 = 用这些头文件构建不出那种运动：cosmos_satellite_builder 只接收质量和半径，也没有任何 cosmos_builder_* 设置函数写入惯量。
sp-s1-p8 = ABI 确实公开的一处主惯量是 cosmos_flight_set_principal_inertia（ABI 修订 7 的增量符号），它保存在飞行控制器上，用来除配平残差的机体系力矩，从不触碰刚体自身的张量。
sp-s2-title = 把自旋衰减掉
sp-s2-p1 = cosmos_builder_set_angular_damping 在构建器上设置速率，命令环的 11 号命令在运行时设置同一个值，两者都拒绝负值。
sp-s2-p2 = 每一步以隐式方式施加阻尼，把自旋除以 1 加 dt 乘速率，这正是 rapier 自己的形式，永远不会过冲到负自旋。
sp-s2-p3 = 因此速率较小时半衰期就是 ln 2 除以速率；下表取下面完整场景使用的 0.25 s 步长。
sp-s2-t1-h1 = 阻尼速率（1/s）
sp-s2-t1-h2 = 每个 0.25 s 步的因子
sp-s2-t1-h3 = 半衰期
sp-s2-t1-r1c1 = 0
sp-s2-t1-r1c2 = 1
sp-s2-t1-r1c3 = 永不
sp-s2-t1-r2c1 = 0.02
sp-s2-t1-r2c2 = 0.995025
sp-s2-t1-r2c3 = 34.7 s
sp-s2-t1-r3c1 = 0.1
sp-s2-t1-r3c2 = 0.975610
sp-s2-t1-r3c3 = 7.0 s
sp-s2-p4 = 构建器设置属于刚体定义；11 号命令把速率放在第一个参数里，参数为负时该命令以 ERR_INVALID_ARGUMENT 被拒绝。
sp-s2-p5 = 速率是一个衰减时钟，不是控制回路：它看不出指向正在丢失，而且在自旋本该停止之后还会继续作用。
sp-s3-title = 用角冲量踢它一脚
sp-s3-p1 = cosmos_body_add_torque_impulse 接收牛米秒，把按逆惯量缩放的冲量加到刚体已有的自旋上，这正是 rapier 用于自己扭矩冲量的关系。
sp-s3-p2 = 这就是它与赋值入口的全部区别：赋值入口替换自旋，而冲量与已有自旋叠加。
sp-s3-t1-h1 = 冲量（N*m*s）
sp-s3-t1-h2 = 自旋变化（rad/s）
sp-s3-t1-h3 = 以 1 rad/s 起步后的自旋
sp-s3-t1-r1c1 = 80
sp-s3-t1-r1c2 = 0.1
sp-s3-t1-r1c3 = 1.1
sp-s3-t1-r2c1 = 400
sp-s3-t1-r2c2 = 0.5
sp-s3-t1-r2c3 = 1.5
sp-s3-t1-r3c1 = 800
sp-s3-t1-r3c2 = 1.0
sp-s3-t1-r3c3 = 2.0
sp-s3-p3 = 命令环的 1 号命令是连续形式：它携带牛米为单位的扭矩，每一步按刚体缓存，姿态按逆惯量乘扭矩乘 dt 纳入。
sp-s3-p4 = 赋值入口、冲量与回读都是 ABI 修订 4 的增量符号：cosmos_body_set_angvel、cosmos_body_add_torque_impulse 和 cosmos_body_angvel_out 是在不改动任何既有签名的前提下新增的，因此按修订 3 头文件构建的宿主仍然能加载，只是无法调用它们。
sp-s4-title = 从 Java 出发：构建器阻尼与命令环
sp-s4-p1 = MPSNative 把构建器设置公开为 cosmosBuilderSetAngularDamping，把共享内存公开为 cosmosWorldCreateSharedArena。
sp-s4-p2 = 它没有为 cosmos 刚体公开自旋赋值入口，也没有公开角冲量入口，所以 Java 宿主自己写命令环：14 号命令携带角速度，5 号命令携带角冲量，11 号命令携带阻尼速率。
sp-s4-p3 = 命令环基址是头偏移 96 处的 u64，协议版本位于 flags 的第 16 到 31 位，一个命令槽 64 字节，类型在偏移 0、刚体索引在偏移 4，偏移 44 的写入计数完成发布。
sp-s4-p4 = 刚体字段是竞技场索引而不是句柄，要检查的是偏移 124 处的计数器：没有声明协议版本的整批命令会以 ERR_UNSUPPORTED 全批拒绝。
sp-s5-title = 完整场景：自旋稳定指向，然后指令化去旋
sp-s5-p1 = 观测卫星的视轴沿机体 +z，自旋也绕这同一条轴，于是视轴与角动量平行，给刚体加自旋不会让目标移动。
sp-s5-p2 = 去旋回路每一步读取世界轴自旋，并沿其反方向施加冲量，于是扭矩没有偏离自旋轴的分量，指向保持原样。
sp-s5-p3 = 每秒 0.5 的增益配上 0.25 s 步长，每步去掉八分之一的自旋：1 rad/s 在十步之后是 0.263076 rad/s，在第 64 步是 0.000194 rad/s。
sp-s5-p4 = 姿态由一次 cosmos_world_dynamic_body_snapshot 调用取得，每个刚体七个 double，四元数顺序为 i、j、k、w，视轴就是旋转矩阵的第三列。
sp-s5-p5 = 要盯的数字是指向误差：自旋从 1 rad/s 降到 0.000194 rad/s 的过程中它始终是零度，这正是自旋稳定带来的东西，也是偏离自旋轴的扭矩会丢掉的。
tr-tag = 实战教程 · 撕裂
tr-title = 软体撕裂：应变阈值与断口之后的拓扑
tr-desc = 给布料薄板设一个断裂应变，一直拉到纤维断开，再看撕裂之后粒子、约束与三角面各自剩下什么。
tr-intro = 本章沿着 soft_body_set_tear_strain 与它在 Java 侧的名字 softBodySetTearStrain 走一遍软体撕裂的完整语义：判定用的是应变而不是长度，只有结构边会断，断开发生在每次步进的开头，粒子一颗都不会少。代码把一张 12 x 10 的薄板拉到超过阈值，再用 soft_body_read_edges、soft_body_read_triangles 与 soft_body_read_stress 把撕裂之后的拓扑读回来，最后对比同一张网格在延展材料与脆性材料下的两种结局。
tr-s1-title = 1. 阈值是应变，不是长度
tr-s1-p1 = soft_body_set_tear_strain 传入的数值是应变：当前边长减去静止长度，再除以静止长度。静止长度在加边的那一刻由当时的粒子间距记录，所以 0.25 表示比静止状态长 25 %，与薄板本身有多长无关。压缩应变为负值，永远不会触发断裂，只有被拉长的一侧会断。
tr-s1-p2 = 判定发生在每次步进的开头：任何一条结构边（XPBD 距离约束或 MassSpring 弹簧，两者都会被检查）的应变严格大于阈值时被丢弃；恰好等于阈值的边保留，所以阈值是允许的最大拉伸，而不是必断点。三角面自己不参与判定，它只在丢掉任意一条边之后被一起删除，表面因此不会继续渲染破口。
tr-s1-t-h1 = 拓扑元素
tr-s1-t-h2 = 撕裂时发生什么
tr-s1-r1c1 = 粒子
tr-s1-r1c2 = 不参与判定，也不会被删除；索引与数量在撕裂前后完全一致。
tr-s1-r2c1 = XPBD 距离约束（含弯曲对角线）
tr-s1-r2c2 = 应变超过阈值的整条移除；弯曲边同样是距离约束，所以弯曲也会被拉断。
tr-s1-r3c1 = MassSpring 弹簧
tr-s1-r3c2 = 同样按应变判定，同样被移除；两种边在同一次判定里一起检查。
tr-s1-r4c1 = 三角形面
tr-s1-r4c2 = 不单独判定；三条边里丢掉任意一条，整个面就被删除。
tr-s1-p3 = 这次修改只动拓扑，不动求解器：断开的瞬间不会补一个冲量，也不会把释放的弹性能变成速度，薄板之后怎么动完全由剩下的边和重力决定。粒子、粒子索引和软体 id 都不受影响，所以粒子数在撕裂前后读出来是一样的。
tr-s2-title = 2. 开关、非法值与判定标准
tr-s2-p1 = 签名是 soft_body_set_tear_strain(world, id, strain_to_break, enabled)，Java 侧为 softBodySetTearStrain(long world, int id, double strainToBreak, int enabled)。enabled 非零且阈值为正才真正开启撕裂；enabled 为 0 等于关掉撕裂，阈值被忽略但调用仍然成功；阈值小于等于 0 被当作非法值，同样只是关掉撕裂，而不是第一步就撕光。
tr-s2-p2 = 返回值是布尔：成功为真，包括关闭与阈值非法被忽略两种情况；id 未知或 world 为空时为假；阈值不是有限数时返回假并写入参数错误，原有的设置保持不变。
tr-s2-p3 = 一个软体同一时间只有一个撕裂标准：soft_body_set_tear_stress 改成轴向力阈值，soft_body_set_tear_energy 改成应变能阈值，soft_body_set_tear_strain 改回应变阈值，后一次调用覆盖前一次，不会叠加。三者都提供了不推进时间就立刻判定一次的入口 soft_body_tear_now，Java 侧为 softBodyTearNow。
tr-s3-title = 3. 把薄板拉到断开
tr-s3-p1 = 要让它断，先把边做软一些：XPBD 的 compliance 越大，边在同样受力下伸得越长，应变才追得上阈值。这里用 2.0e-3 的 compliance，让 0.25 的应变在几帧内就能达到；compliance 为 0 的硬边几乎不伸长，无论拉多久都不会触发撕裂。
tr-s3-p2 = 边必须在薄板还平的时候加：距离约束的静止长度取加边那一刻的粒子间距，先拉变形再加边，静止长度就变成了拉伸后的长度，应变会从零重新开始。这里整排顶行固定，其余粒子自由，重力给到 -39.24，是世界重力的四倍，再对底行每颗粒子加一次向下的冲量，相当于抓住底边猛拽一把。
tr-s3-p3 = 之后正常步进即可：每一帧开头先判定应变并断边，再解算剩下的约束。代码用边数变化来判断什么时候断完，因为撕裂本身不产生事件：这套 ABI 里只有碰撞事件与接触力事件两种事件环，断边只能靠自己对比计数。
tr-s4-title = 4. 撕裂之后剩下什么
tr-s4-p1 = 撕裂只动三张表：距离约束、弹簧和三角面。粒子表一格都不删，所以粒子数不变、索引不变，断口两侧的粒子仍然属于同一个软体、同一个 id；不会分裂成两个软体，也不需要重新绑定任何句柄。
tr-s4-t-h1 = 读回入口
tr-s4-t-h2 = 撕裂之后的变化
tr-s4-r1c1 = soft_body_particle_count 与 soft_body_read_particles
tr-s4-r1c2 = 数量与顺序都不变，位置照常更新。
tr-s4-r2c1 = soft_body_read_edges
tr-s4-r2c2 = 返回剩余边数，缓冲区容量不足时按容量截断，但返回值仍是真实总数。
tr-s4-r3c1 = soft_body_read_triangles
tr-s4-r3c2 = 丢掉任意一条边的三角面消失，剩余面数随之下降。
tr-s4-r4c1 = soft_body_read_stress
tr-s4-r4c2 = 按剩余边的顺序返回逐边应变，正好可以用来做还要断哪一条的可视化。
tr-s4-r5c1 = 软体 id 与粒子索引
tr-s4-r5c2 = 都不变；断开的两半仍然属于同一个软体。
tr-s4-p2 = 自碰撞的语义也跟着变：解算时它把中心距离小于两倍半径的自由粒子对推开，但会跳过仍由距离约束直接相连的粒子对，免得把已有的边误当成碰撞。边一断，这一对就不再被跳过，断口两侧一旦靠得比两倍半径更近就会被推开，所以裂开的两片会分开，而不是穿进彼此。
tr-s4-p3 = 解算器那边是一次重建而不是一次修补：拓扑变化会把软体标记为需要重建，下一步之前按剩下的边重建求解器里的镜像，并把当前速度带过去，所以撕裂不会让薄板凭空停住一帧。重建只保留剩下的拓扑，撕裂产生的碎片不会被当成新的软体。
tr-s4-p4 = 撕裂不可逆：断掉的边不会自己长回来，把阈值关掉只是停止以后继续断，已经丢掉的边和面不会恢复。想回到完整薄板只有两条路：用 soft_body_save_state 事先存下状态、再用 soft_body_restore_state 换回来，或者重新建一张薄板并把边重新加一遍。
tr-s5-title = 5. 延展薄板与脆性薄板
tr-s5-p1 = 同一张网格、同一套加载，只改撕裂阈值就能得到两种完全不同的结局：阈值决定拉多长才断，而实际应变由 compliance 与载荷共同决定。这里两边都用 2.0e-3 的 compliance 与四倍重力，顶行附近的应变达不到 0.60，却远高于 0.03，所以延展那张只是被拉长，脆性那张在第一帧就成片崩开。
tr-s5-t-h1 = 表现
tr-s5-t-h2 = 延展薄板
tr-s5-t-h3 = 脆性薄板
tr-s5-r1c1 = 撕裂阈值
tr-s5-r1c2 = 0.60，需要 60 % 应变才断
tr-s5-r1c3 = 0.03，3 % 应变就断
tr-s5-r2c1 = 同一套四倍重力下的应变
tr-s5-r2c2 = 顶行附近达不到阈值，薄板保持完整
tr-s5-r2c3 = 远高于阈值，竖直方向的边成片断开
tr-s5-r3c1 = 断口形态
tr-s5-r3c2 = 把载荷再加大，只有固定端附近的少数几条边先断
tr-s5-r3c3 = 一两帧内裂口横穿整张薄板
tr-s5-r4c1 = 之后的行为
tr-s5-r4c2 = 继续拉伸并保持完整，仍然能承重
tr-s5-r4c3 = 大部分约束消失，薄板散成小块落下
tr-s5-p2 = 两个极限都不该出现在成品里：阈值高于材料能承受的应变，撕裂永远不会发生，等于关掉；阈值低于第一步的应变，第一帧就把能断的都断掉。合适的取值总是落在两者之间，并且要和 compliance 一起调。
tr-s6-title = 6. 完整的撕裂场景
tr-s6-p1 = 下面这个类收束全章：建一张 12 x 10 的 XPBD 薄板，整排顶行固定，设好 0.25 的撕裂阈值与半径 0.1 的自碰撞，然后用四倍重力加一次底行冲量把它拉断，最后打印粒子数、边数、面数与最大应变。
tr-s6-p2 = 输出里粒子数始终是 120，也就是 12 乘 10，而边数与面数只减不增；如果边数在一帧里大幅下降，说明阈值定得太低，整张薄板在第一帧就崩开了。
tr-s6-p3 = 把阈值改成 0.60 就得到第 5 节里的延展版本：同一套加载下薄板只被拉长、不会断开；改成 0.03 则是脆性版本，第一帧就成片崩开。
td-tag = // 实战教程 · 龙卷碎屑
td-title = 碎屑场上的龙卷：抬升、旋转、抛掷
td-desc = 一个漏斗下的散落木箱与颗粒床：注册源，按 Rankine 廓线测量切向风，统计碎屑造成的接触，并找出风场不再可信的高度与半径。
td-intro = 本章在碎屑场上驱动一个龙卷。disasterAddTornado 注册源，disasterAdvance 移动它的基点，disasterSampleWind 只读取风场、不改动世界，disasterApplyForces 在 worldStep 积分之前把风场变成每个动态刚体上的风阻。切向速度在一圈圈采样点上量出，并与模型实现的 Rankine 廓线对比；碎屑的接触从碰撞事件环里统计；最后一节跟踪颗粒床，它从不直接吃到风阻，只能通过耦合生成的代理球跟随涡旋。
td-s1-title = 1. 碎屑场与它的源
td-s1-p1 = 场景是一块 300 米的地面、五个半径 15、30、60、90 和 150 米的环上共 40 个 0.6 米动态木箱，以及 x = 40 米处 800 颗颗粒的床。每个环上 8 个木箱，所以一个环在核心内、一个正好在核心边缘、三个采样 1/r 的尾部。漏斗轴竖直穿过原点，基点位于广场下方 750 米：上升气流是基点以上高度的正弦函数，所以把基点放在地面上，碎屑处的竖直风恰好是零。
td-s1-p2 = 每个碎屑碰撞体都带 0x1，也就是 ActiveEvents::COLLISION_EVENTS，这样它的接触才会进入事件环、才能被统计。地面是没有任何事件位的固定刚体，这就够了：一对碰撞体里只要有一个带位就会发出事件，所以木箱撞地会通过木箱这一侧报出来。
td-s1-p3 = 注册只校验头文件写明要校验的东西：max_wind、core_radius 与 top_height 必须为正，spin 必须是非零有限值并且只保留符号，updraft_fraction 被夹到 0 到 1，base 与 translation 必须有限。被拒绝的调用返回 ERR_INVALID_ARGUMENT 且不写 id；成功的调用返回 ERR_OK，并把之后 disasterRemove 要用的稳定源 id 写进 out 槽。
td-s2-title = 2. 参数与它们的含义
td-s2-p1 = 左列是 C 头使用的名字；disasterAddTornado 的 Java 参数顺序是 base、max_wind、core_radius、top_height、translation、spin、updraft_fraction、out_id。风场没有别的可调项：形状就是 Rankine 廓线加一条正弦。
td-s2-t-h1 = 参数
td-s2-t-h2 = 含义
td-s2-t-r1c1 = base
td-s2-t-r1c2 = 竖直轴穿过的点，也是整条廓线测量高度的原点。基点在地面以下完全合法，本场景正是用它把碎屑放到上升气流的峰值处。
td-s2-t-r2c1 = max_wind
td-s2-t-r2c2 = 核心边缘处的切向风，单位 m/s。它是廓线的峰值，不是地面处的风；在核心之外按 core_radius 除以 r 衰减。
td-s2-t-r3c1 = core_radius
td-s2-t-r3c2 = 核心半径 Rc，单位米。在它以内切向风从轴上的零开始线性增长；在它以外按 Rc 除以 r 衰减，没有外侧截断。
td-s2-t-r4c1 = top_height
td-s2-t-r4c2 = 漏斗相对基点的高度，单位米。在它以下风保持全强度；在它以上风线性衰减，并在这个高度的两倍处变为零，所以本场景里全强度到广场上方 750 米为止，到 2250 米风就没有了。
td-s2-t-r5c1 = translation
td-s2-t-r5c2 = 加到每个采样点上的速度，单位 m/s，也是 disasterAdvance 移动基点所用的速度。它从不衰减，所以远场只剩平移。
td-s2-t-r6c1 = spin
td-s2-t-r6c2 = 旋转方向。只保留符号，+1 是逆时针、-1 是顺时针，0 或非有限值会被拒绝。
td-s2-t-r7c1 = updraft_fraction
td-s2-t-r7c2 = 上升气流峰值占 max_wind 的比例，被夹到 0 到 1。竖直风是基点以上高度的正弦，并且集中在核心内，所以它在基点处和顶部都恰好为零。
td-s2-p2 = 下面这些数字都从这七个值算出来。核心边缘的切向风是 80 m/s；30 米处是 40，120 米处仍然是 40，因为衰减是倒数关系，240 米处是 20，1200 米处是 4，正好等于平移速度，所以超过这个半径之后平移压过旋转。水平方向没有截断：涡旋部分按 Rc 除以 r 衰减，不像竖直方向那样会被关掉。竖直方向，全强度到广场上方 750 米，1500 米处半强度，2250 米处为零；上升气流在地面处达到 28 m/s 的峰值，因为基点在地下 750 米。
td-s3-title = 3. 与 Rankine 廓线对比
td-s3-p1 = 在地面上按半径取一圈采样点，减掉平移，再与引擎自己计算的表达式对比。第二个循环沿核心边缘扫高度，并在同样的点读压力亏损。
td-s3-p2 = 两列精确到最后一位打印出来的数字，而不是大致相等：水平风减掉平移就是同一个表达式给出的切向速度，因为龙卷只加旋转和上升气流，没有径向分量。在轴上切向部分为零，所以轴上的物体只感受到上升气流和平移。
td-s3-p3 = 竖直扫描正是模型露出边界的地方。750 米处上升气流已经降到零，而切向风仍是全强度；1500 米处切向风减半；2250 米处涡旋部分恰好为零，只剩 4 m/s 的平移。压力亏损并不跟随这条衰减曲线：它一直保持 3920 Pa 到 2250 米，只有超过之后才归零，因为采样器是把高度与顶部高度的两倍作比较，而不是乘上线性因子。请把亏损当作核心量，而不是当地压力。
td-s4-title = 4. 帧顺序与撞击计数
td-s4-p1 = 顺序是固定的：advance、sample、apply、step。disasterAdvance 先用平移乘 dt 移动基点，这样采样和施力看到的是同一个漏斗；采样是只读的，可以安全跳过；disasterApplyForces 为即将到来的这一步给每个刚体加一次风力；worldStep 积分它，并在步末清除力，而清除是默认行为。
td-s4-p2 = 两个计数都是每次调用的语义。out_body_count 统计吃到非零风力的刚体数，由于平移被加到每个采样点上，它实际上就是动态刚体的数量：每个木箱，以及耦合存在之后颗粒床的每个代理球。out_impact_count 是冰雹冲量的个数，所以只注册龙卷时它每一帧都是 0，碎屑计数必须另找来源。
td-s4-p3 = 来源就是碰撞事件环。在第一步之前安装一次，每步排空一次，读 32 字节的记录：started 在字节 0，两个碰撞体句柄在字节 8 和 16，sensor 在字节 24。只有新接触的对才有用，而且只有至少一个碰撞体带事件位的对才会出现。环满时会丢掉最新的事件，所以容量要按一步可能开始的对数留足。
td-s4-p4 = 施力这一步本身还有两点值得知道。它是在刚体平移处采样风场，而不是在质心处，因为质心缓存只会被步进刷新。它对本次调用里的每个刚体使用同一个参考面积，所以 0.36 平方米是这一帧的属性，而不是某个木箱的属性；一旦颗粒代理也出现在同一个世界里，这一点就很关键。
td-s5-title = 5. 涡旋里的颗粒床
td-s5-p1 = 颗粒体用 softGranularCreate 创建：每颗颗粒的重力、一个只校验不存储的粒子半径，以及法向刚度、法向阻尼、摩擦和切向阻尼这四个 DEM 参数。真正用来构建接触的半径是传给 softGranularEnableCollision 的那个，它为每颗颗粒建一个球碰撞体。
td-s5-p2 = 没有那次耦合调用，颗粒床永远感受不到龙卷。disasterApplyForces 遍历的是世界的刚体，颗粒云不在其中，所以未耦合的云只服从自己的重力和内部斥力。打开耦合之后，每颗颗粒都会得到一个动态代理刚体，重力比例为零、质量等于颗粒质量，并附一个继承 DEM 摩擦的球碰撞体；这些代理就是普通的动态刚体，风力这一步确实会作用到它们。
td-s5-p3 = worldStep 内部的顺序解释了颗粒保留了什么。颗粒位姿先写进它的代理，刚体步进让代理与地面和碎屑求解，接触后的位姿再读回颗粒，最后 DEM 积分器才带着自己的重力和斥力在其上运行。所以风在 DEM 步进之前就作用到颗粒，而且不会被它覆盖。
td-s5-p4 = 在涡旋里，颗粒床是被沿切线剥离的，而不是被吸向内侧，因为龙卷模型没有径向入流：水平风是纯切向的，颗粒唯一的向内运动来自接触。上升气流在正弦不为零的地方把它抬起，这也是把基点放到地面以下的原因。参考面积是陷阱：适合木箱的 0.36 平方米大约是 5 厘米颗粒截面积的 46 倍，所以同一次调用会过度驱动颗粒床；之后再加颗粒还要再调一次 softGranularEnableCollision，因为它会按当前数量重建代理集合。
td-s6-title = 6. 完整的涡旋场景
td-s6-p1 = 一个完整程序，从地面到最后一帧：五个环上的 40 个木箱、带代理的 800 颗颗粒、一个基点在地下 750 米的龙卷、900 步 advance、apply、step，每帧排空碰撞环，并且每秒打印一次风、两个计数以及某个木箱的高度和竖直速度。
td-s6-p2 = 这个场景也是看模型边界的最短路径：把基点抬到地面，碎屑处的竖直风就恰好为零，任何抬升都只能来自接触；把 max_wind 减半，整条廓线都减半；去掉颗粒耦合，颗粒床就完全感受不到风；而同一个源移除两次会返回 ERR_NOT_FOUND，因为第一次移除之后 id 就不在了。
nav-tutorial-ccd = 连续碰撞
nav-tutorial-tear = 软体撕裂
nav-tutorial-tornado = 龙卷碎片
nav-tutorial-hail = 冰雹损伤
nav-tutorial-spin = 姿态与自旋
nav-tutorial-jupiter = 木星弹弓

sb-tag = 实战教程 · 恒星
sb-title = 从恒星到黑洞
sb-desc = 25 太阳质量恒星的一生：分子云、主序、铁核塌缩、超新星、史瓦西黑洞，并把它放进 cosmos 里做轨道验证。
sb-intro = 这一章按质量走完一条恒星演化链，每个阶段都给出可核对的数字和对应的公式入口；最后把黑洞作为引力源放进 cosmos，用一条 1000 倍史瓦西半径的圆轨道标出引擎的适用范围。
sb-s1-title = 1. 分子云到原恒星
sb-s1-p1 = 冷分子云要塌缩，尺度必须超过 Jeans 长度、质量必须超过 Jeans 质量；两个判据都由温度、密度和平均分子量决定，公式层各有一个出口。
sb-s1-p2 = 10 K、1e-16 kg/m³、平均分子量 2.33 时，Jeans 质量约 2.36e30 kg（1.19 太阳质量），Jeans 长度约 4.08e15 m（0.43 光年）——一个典型致密云核的量级。
sb-s1-p3 = 质量越大，塌缩越快、中心越热，主序寿命也越短；25 太阳质量从一开始就注定不会以白矮星收场。
sb-s2-title = 2. 主序：光度、半径与寿命
sb-s2-p1 = 主序靠核心氢聚变支撑。经验关系是 L ∝ M^3.5、R ∝ M^0.8、t ∝ M^-2.5，三个出口都在 astrophysics 里。
sb-s2-p2 = 25 太阳质量给出 78 125 倍太阳光度、13.13 倍太阳半径、320 万年寿命——只有太阳 100 亿年的约三千分之一。
sb-s2-p3 = 短寿命加上强星风，让这类恒星很快离开主序，进入红超巨星阶段。
sb-s3-title = 3. 红巨星与铁核塌缩
sb-s3-p1 = 核心氢耗尽后壳层燃烧，核心收缩到电子退化压支撑；钱德拉塞卡极限 1.44 太阳质量（约 2.86e30 kg）是白矮星能撑住的上限。
sb-s3-p2 = 25 太阳质量的铁核远超这个上限，电子退化压不住，核心在不到一秒内塌缩；外层反弹形成超新星，遗迹质量决定留下中子星还是黑洞（分界约 2 到 3 太阳质量，观测上仍有争议）。
sb-s4-title = 4. 超新星：镍 56 的衰变
sb-s4-p1 = 超新星光变的主要能量来自 ⁵⁶Ni → ⁵⁶Co → ⁵⁶Fe 的衰变链，公式层用指数拟合，时间常数 8.76 天、比能量 3.90e13 J/kg。
sb-s4-p2 = 0.4 太阳质量的镍在第 0、50、100 天的模型输出分别是 3.102e43、1.030e41、3.419e38，衰减比例才是可靠的用法。
sb-s4-note = 注意：仓库把这个出口命名为 luminosity，但 ε 的量纲是 J/kg，乘积是模型的能量预算，不是标定过的绝对光变。用它比较衰减比例，别直接当峰值亮度引用。
sb-s5-title = 5. 黑洞几何：视界、光子球、ISCO
sb-s5-p1 = 25 太阳质量全部塌缩成史瓦西黑洞：视界 rs = 2GM/c² = 73.83 km，光子球 1.5 rs = 110.75 km，ISCO 3 rs = 221.50 km。
sb-s5-p2 = ISCO 处的引力红移 z = 1/√(1−rs/r) − 1 = 0.2247，远处观测到的频率比发射时低约 18.3%。
sb-s5-p3 = 霍金温度只有 2.468e-9 K，远低于 2.7 K 的宇宙微波背景，所以真实黑洞在吸积而不是蒸发。
sb-s5-p4 = 若以 1e-8 太阳质量/年的吸积率喂它，Shakura-Sunyaev 盘在 10 rs 处的有效温度约 1.49e6 K，落在软 X 射线波段。
sb-s6-title = 6. 把黑洞放进 cosmos
sb-s6-p1 = 黑洞在这里就是一个固定 body 的引力源：cosmos_fixed_body_builder 建在原点，insert_body_as_gravity_source 把 25 太阳质量登记进 n-body 源；探针用 satellite_builder 放在 1000 rs。
sb-s6-p2 = 1000 rs 处圆速度 6 703.6 km/s（2.24% c），周期 69.2 秒，仍在牛顿近似可用的范围；每步读回位置与速度，用比能量 E = v²/2 − GM/r 检查积分是否守恒。
sb-s6-p3 = 把半径缩到 10 rs，圆速度升到 0.224 c、周期只有 0.069 秒，强场效应不能再忽略；引擎的引力源仍是牛顿点质量，这一段的数值只用于展示，不用于物理论证。
sb-s6-note = 关键限制：Newtonian 积分器没有 ISCO 的概念。把探针放到 2.5 rs，它照样会给出一个稳定的圆轨道，但相对论说不存在稳定圆轨道——ISCO 是判断两体近似何时失效的界，不是引擎的开关。
sb-s7-title = 7. 一条可复现的检查清单
sb-s7-p1 = 质量决定寿命与遗迹类型；rs、光子球、ISCO、红移、霍金温度五个数决定黑洞的观测量级；在引擎里只用点质量引力源，并让轨道半径大于约 100 rs 再相信 Newtonian 结果。

nav-tutorial-star-blackhole = 从恒星到黑洞

ma-tag = // 教程 · 地球到火星
ma-title = 地球到火星：一次霍曼转移
ma-desc = 一次完整的 mps-cosmos 转移：来自公式层的火星数据、霍曼预算、会合窗口，以及一个 C 程序——搭日心世界、点火、滑行 258.87 天，再读回抵达半径。
ma-intro = 本章用半条椭圆从地球平均轨道飞到火星平均轨道。所有数字都是解析的：公式层提供火星参数与霍曼入口，会合周期决定出发窗口何时真正出现，页末的程序在 cosmos C ABI 上飞完这趟转移并把抵达半径读回来。
ma-s1-title = 1. 火星数据和两个轨道半径
ma-s1-p1 = 这趟转移需要六个数。太阳引力常数、火星引力常数和火星赤道半径是公式层的常量；两个轨道半径则是星历表的平均根数，以天文单位给出，再乘以精确的 AU 常量。
ma-s1-p2 = 火星那一行还带着扁率和带谐项。它们不参与霍曼转移，但扁率解释了本页为什么引用赤道半径：极半径是 3 376 185 m，短了 20 005 m。
ma-s1-th1 = 常量
ma-s1-th2 = 数值
ma-s1-th3 = 出处
ma-s1-r1c1 = MARS_GM
ma-s1-r1c2 = 4.282837362e13 m^3/s^2
ma-s1-r1c3 = mps-formula celestial_data
ma-s1-r2c1 = MARS_EQ_RADIUS
ma-s1-r2c2 = 3 396 190 m
ma-s1-r2c3 = mps-formula celestial_data
ma-s1-r3c1 = MARS_FLATTENING
ma-s1-r3c2 = 1 / 169.77
ma-s1-r3c3 = mps-formula celestial_data
ma-s1-r4c1 = MARS_J2
ma-s1-r4c2 = 1.960454e-3
ma-s1-r4c3 = mps-formula celestial_data
ma-s1-r5c1 = SUN_GM
ma-s1-r5c2 = 1.3271244004193938e20 m^3/s^2
ma-s1-r5c3 = mps-formula celestial_data
ma-s1-r6c1 = AU
ma-s1-r6c2 = 149 597 870 700 m
ma-s1-r6c3 = mps-formula constants
ma-s1-r7c1 = 地球半长轴
ma-s1-r7c2 = 1.00000261 AU = 1.49598261e11 m
ma-s1-r7c3 = mps-formula ephemeris，JPL 表 1
ma-s1-r8c1 = 火星半长轴
ma-s1-r8c2 = 1.52371034 AU = 2.27943822e11 m
ma-s1-r8c3 = mps-formula ephemeris，JPL 表 1
ma-s1-p3 = 两个半径都是平均值，根数名义上适用于 1800 至 2050 年。火星偏心率是 0.0934，所以真正飞行时要按火星的实际位置重算出发速度增量，而不是按平均半径；本页的预算就是平均半径那一套。
ma-s2-title = 2. 霍曼预算
ma-s2-p1 = 霍曼转移是在一条椭圆上的两次切向冲量：椭圆的近日点是出发半径 r1，远日点是抵达半径 r2。转移半长轴是 a_t = (r1 + r2) / 2，活力公式给出两端的速度，每次冲量都是与该半径处圆速度之差。
ma-s2-p2 = 取 r1 = 1.49598261e11 m、r2 = 2.27943822e11 m，圆速度是 29 784.65 与 24 129.14 m/s，转移两端速度是 32 729.45 与 21 480.16 m/s，出发冲量是 2 944.80 m/s，抵达冲量是 2 648.98 m/s，合计 5 593.79 m/s；飞行时间是 pi sqrt(a_t^3 / mu) = 22 366 452.89 s，也就是 258.87 天。
ma-s2-p3 = 火星那一行自己的引力常数和半径回答的是另一个问题。sqrt(4.282837362e13 / 3396190) = 3 551.16 m/s 是火星赤道正上方的圆速度，火星中心的入轨要对付的是它；日心抵达速度 24 129.14 m/s 与它不可比。
ma-s2-p4 = 公式层公开的入口是 hohmann_transfer，返回 delta_v1、delta_v2、total_delta_v 和 transfer_time。cosmos ABI 只包了出发那一半，即 cosmos_hohmann_departure_velocity：它沿当前速度加上 delta_v1，不写任何刚体；两者都必须复现上面的数字。对不上意味着 mu 或半径取错，不是调参问题。
ma-s3-title = 3. 会合窗口
ma-s3-p1 = 霍曼转移到达的是目标半径，不是目标本身。飞船抵达时火星必须正好在转移椭圆的另一端，让这件事成立的那个角度就是出发相位角。
ma-s3-p2 = 解析规则：火星必须领先地球半圈减去火星在飞船滑行期间扫过的角度。火星在 258.87 天里扫过 135.65 度，所以出发相位角是 44.35 度。地球在同一区间扫过 255.14 度，因此抵达时火星落在落后地球 75.14 度的位置，地火夹角在这趟转移中闭合了 119.49 度。
ma-s3-p3 = 公式层没有发射窗口扫描，所以本页的窗口数字全是解析的，页面上也这样标注。最接近的公开入口是 rendezvous_phase_angle：它接收太阳引力常数和两个半径，复现同一个 44.35 度；需要某个日期的日心位置时，用的是星历表。
ma-s3-p4 = 窗口按会合周期重复。地球平均角速度是 1.990976e-7 rad/s，即 365.26 天；火星是 1.058557e-7 rad/s，即 686.99 天；所以会合周期是 2 pi / (n_earth - n_mars) = 67 385 835 s，也就是 779.93 天、2.135 年或 25.62 个月。
ma-s3-p5 = 下一个窗口在一个会合周期之后打开，相位角相同；因此这里的平均半径数字描述的是每一个窗口，而不是某一次特定的发射机会。
ma-s4-title = 4. 完整的转移程序
ma-s4-p1 = 这个程序只包含 cosmos.h。rigid_body.h 和 cosmos.h 都 typedef struct Bool，同一个编译单元不能同时包含两者；公式层的预算就是上面的 Rust 代码块，C 程序通过 cosmos 头文件里的 cosmos_hohmann_departure_velocity 拿到同一个霍曼出发速度。
ma-s4-p2 = 世界是日心的。中央天体 0 是太阳，用于诊断；cosmos_world_add_celestial 以 0 阶球谐注册积分器读取的质点场；不注册地球和火星的源，因为天体源位于世界原点，行星位置属于星历表，不属于这个二体世界。
ma-s4-p3 = 飞船从地球平均轨道起步，速度是圆速度 29 784.65 m/s，在 xy 平面内顺行。冲量以命令类型 4 写入共享 arena，大小是质量乘速度增量，即 1.4724e7 N s，下一步把它排空。强制握手在 flags 的 16 至 32 位声明命令协议 3；被拒命令数大于零是缺陷，不是容差。
ma-s4-p4 = 滑行是半条转移椭圆。在 10 s 的步长上限下，22 366 452.89 s 是 2 236 645 步；循环按这个步数退出，而不是按半径判据，因为抵达半径正是要检查的结果。
ma-s4-p5 = 读回就是结论。抵达时的位置模长必须是火星平均轨道半径 2.27943822e11 m，速度必须是转移远日点速度 21 480.16 m/s，而同一平面内圆化还需要的速度增量是 2 648.98 m/s。
ma-s4-note = 冲量的单位是 N s，不是 m/s。arena 消费的是质量乘速度增量，所以预算与点火之间任何质量变化都会重新缩放写进槽位的那个数。
ma-s4-p6 = 程序打印的是 r / r2 这个比值，而不是一个断言。积分误差、抽干顺序和步长量化都会改变最后几位，所以比值才是诚实的报告：1.000000 就是一次正确的转移，第三位小数就偏掉则说明半径取错、mu 取错或者冲量方向打反。
rz-tag = // 教程 · 交会对接
rz-title = 交会对接：相位等待、转移与逼近
rz-desc = 一颗追踪器从低 100 km 的轨道出发，先用相位等待追上目标器，再用霍曼式转移闭合高度差，最后用 Clohessy-Wiltshire 方程完成短程逼近，并按距离与接近率阈值判定对接。
rz-intro = 本章让一颗追踪器与近地轨道上的目标器交会，并让每个数字都可追溯：追踪器所在的下方轨道就是相位等待轨道，转移用的是引擎自己的霍曼入口，最后一段逼近用 Clohessy-Wiltshire 状态矩阵，而对接触的判断取自实测距离与接近率，不取自计划。目标器沿 7 000 km 圆轨道飞行，追踪器从低 100 km、落后 10 度的位置出发；步长 1 秒，地球按 0 阶质点场参与计算，两个航天器的建体半径都是 5 m，这个半径只决定惯量，不建碰撞体。
rz-s1-title = 1. 相位等待
rz-s1-p1 = 追踪器从 6 900 000 m 圆轨道出发，目标器在 7 000 000 m 圆轨道上，两者同平面同向。圆轨道速度是 sqrt(mu / r)，分别为 7 600.54 与 7 546.05 m/s；平均角速度是 sqrt(mu / r^3)，分别为 1.1015273e-3 与 1.0780076e-3 rad/s；周期分别为 5 704.07 与 5 828.52 s。
rz-s1-p2 = 真正干活的是两者之差：n_c - n_t = 2.35197e-5 rad/s，所以追踪器每转一圈追上 7.6867 度。要消掉的角度由转移决定，并不只是初始的 10 度。
rz-s1-p3 = 转移要求目标器提前一个相位角 pi - n_t t_tr，其中 t_tr 是转移椭圆周期的一半。a_t = (r_c + r_t) / 2 = 6 950 000 m 给出 t_tr = 2 883.09 s，于是提前角为 0.0335997 rad，即 1.9251 度；相位等待只需消掉 8.0749 度，按 2.35197e-5 rad/s 算是 5 992.15 s。
rz-s1-p4 = 公式层入口回答的是另一种设计：若要让相位在一次公转内正好消掉这个角度，相位轨道周期应是 P_t (1 - 0.1409332 / 2 pi) = 5 697.78 s，半长轴 6 894 930 m，比目标低 105.07 km。追踪器所在的圆轨道比它高 5 070 m，周期长 6.29 s，因此需要 1.05 圈；程序于是等实测角度，而不是数圈数。
rz-s1-p5 = 下面这段循环读两个位置，用目标器角度减去追踪器角度，然后一步步走到该角度不大于提前角为止。一步是 2.35197e-5 rad 的漂移，所以点火时刻与设计相位的偏差不超过 164.6 m。
rz-s1-th1 = 量
rz-s1-th2 = 数值
rz-s1-th3 = 来源
rz-s1-r1 = 目标器平均角速度
rz-s1-r2 = 每圈追上多少相位
rz-s1-r3 = 等到提前角所需的时间
rz-s1-r4 = 一圈消掉相位的轨道
rz-s2-title = 2. 转移
rz-s2-p1 = 转移是一条霍曼椭圆，近地点在追踪器的圆轨道、远地点在目标器的圆轨道：a_t = 6 950 000 m，周期 5 766.18 s，所以滑行一半是 2 883.09 s。两次点火分别是追踪器半径处的 27.2911 m/s 与目标半径处的 27.1931 m/s，合计 54.4841 m/s。
rz-s2-p2 = 出发点火不是手抄的：cosmos_hohmann_departure_velocity 接收 mu、两个半径与当前速度，返回沿同一方向加速后的速度，它与当前速度之差就是冲量。到达点火匹配的是目标器的速度矢量而不是速率，因为追踪器到达时还带一点径向分量，只配速率会留下漂移。
rz-s2-p3 = 每次点火就是一次 cosmos_apply_body_burn：它执行有限点火步，写入新质量与新速度。该入口消耗 min(flow dt, m - m_dry) 的质量，并按 delta_v = (thrust / 平均质量) dt 沿单位方向加速；把它反解就得到 consumed = m dv / (Isp g0 + dv / 2) 与质量流 consumed / dt，于是以 delta-v 下达的点火正好买到该 delta-v。
rz-s2-p4 = 在 1 000 kg 与 300 s 下，出发点火花掉 9.23 kg，到达点火花掉 9.12 kg：第二次更小，因为第一次已经把 9.23 kg 从飞行器上拿走，而反解读的是当下的质量。
rz-s3-title = 3. 希尔坐标系与 Clohessy-Wiltshire 方程
rz-s3-p1 = 最后一段是相对运动，属于目标器的希尔坐标系：x 沿半径朝外，y 沿运动方向，z 垂直于轨道面。在这个坐标系里，把二体问题在圆轨道附近线性化就得到 Clohessy-Wiltshire 方程组，x'' - 2 n y' - 3 n^2 x = 0，y'' + 2 n x' = 0，z'' + n^2 z = 0，n 是目标器的平均角速度。
rz-s3-p2 = x 方程里有两项最要紧：3 n^2 x 是潮汐梯度，2 n y' 是科里奥利耦合，它把沿迹速度变成径向漂移。也正因为这一项，追踪器不能只对着目标器点火：1 m/s 的沿迹冲量会在半个周期后把它抬高 2 v / n = 1 855 m，一个完整周期后又回到原处。
rz-s3-p3 = 解是一个 6x6 状态矩阵。平面内两块把 x 与 y 耦合在一起，z 是独立的振子。给定飞行时间 T，令 c = cos nT、s = sin nT，速度对位置的响应是 Phi_rv = [[s/n, 2(1-c)/n], [-2(1-c)/n, 4s/n - 3T]]，初始位置那块是 Phi_rr = [[4 - 3c, 0], [6(s - nT), 1]]。
rz-s3-p4 = 逼近用的就是双冲量交会：解 Phi_rv v0 = x_target - Phi_rr x0，得到让追踪器在 T 后落在停泊点的速度，用 v0 减去实测速度点火，滑行 T，再把剩下的速度烧掉。T = 900 s 时 c = 0.5651289、s = 0.8250026；从落后 2 000 m、相对速度为零出发，计划是 v0 = (-1.7139, 1.6257) m/s。
rz-s3-p5 = 另一端同样成立：900 s 后 CW 流把追踪器送到 y = -30.0000 m 的停泊点，速度是 (1.7139, 1.6257) m/s，所以第二次点火正是它的反向。两次都是 2.3623 m/s，而逐秒积分的流与状态矩阵只差 0.4 mm，下面这段 Rust 用 cw_derivative 一步步积分来核对这一点。
rz-s3-p6 = 计划的大小随间距走：1 970 m 的接近量要 2.3623 m/s，折合每米 1.20 mm/s。一步相位误差留下的 165 m 间距只对应 0.16 m/s，所以转移之后的逼近冲量本来就该这么小；若打印出的间距大得多，先怀疑点火时刻而不是逼近公式。
rz-s4-title = 4. 逼近与对接判定
rz-s4-p1 = 输入是实测状态。两个天体都用 cosmos_body_translation_out 与 cosmos_body_linvel_out 读出，坐标系由目标器的半径与速度搭成，相对速度要先减掉 omega x rho，因为希尔坐标系自己在以 n 转动。少了这一项，沿迹偏置会变成一个假的径向速度：30 m 处是 32 mm/s，60 km 处是 64.68 m/s。
rz-s4-p2 = 计划飞到目标器后方 30 m 的停泊点，而不是目标器本身，这样判定里的距离才有意义，最后几米留给滑翔斜率。两次点火与中间滑行见下：第二次点火把旋转坐标系里的速度反向，于是追踪器与目标器同转，接近率为零。
rz-s4-p3 = 判定在刹停点火之后从刚体上取数：距离是位置差的长度，接近率是距离变化率的相反数。第二项里坐标系的转动自动消失，因为 omega x rho 沿 rho 没有分量，所以两个坐标系给出同一个数。
rz-s4-p4 = 阈值是 50 m 与 0.10 m/s：停泊点在 30 m，所以距离这一项只有在逼近偏出 20 m 以上时才会失败，接近率这一项则只在刹停没点着时失败。刹停之前同样的读数在 2 000 m 例子里是 1.63 m/s，正是第二次点火要去掉的部分。
rz-s4-p5 = 滑翔斜率入口是下一步而不是这一步：30 m 处斜率为 0.003 时它给出 0.09 m/s，而 33.3 m 以外由 0.10 m/s 的上限接管，所以指令永远不会超过对接限速。缓冲器入口给随后那次接触定价：0.09 m/s 与 800 kg 约化质量需要吸收 4.05 J，它的行程参数只做校验，不进入数值。
rz-s5-title = 5. 易错点
rz-s5-li-1 = 一步相位在 7 000 km 高度就是 164.6 m，而相位是量出来再一步步走的，不是解出来的：转移会落在目标器前后一两百米的范围内，逼近就从那里开始。先看打印出的间距，再去信任何按别的间距算出来的计划。
rz-s5-li-2 = 希尔坐标系在转，所以世界速度差不是坐标系里的相对速度。不减掉 omega x rho，径向通道一开始就带着假速度，CW 计划会一路去修正它。
rz-s5-li-3 = 冲量不是推进剂：arena 的 ApplyImpulse 不耗质量，cosmos_apply_body_burn 耗质量。计划按 m/s 写、实际走点火入口时，必须按平均质量规则反解消耗量，否则下一次点火的起始质量与每次冲量都在错的数上。
rz-s5-li-4 = cosmos_separation_between_bodies 是给坐标系图里的两个刚体用的；两个直接插入的刚体没有坐标系，它只会回答 UNKNOWN_FRAME，所以这里的距离是两次位置读数之差。
rz-s5-li-5 = 两个发布头各有一个 typedef struct Bool：cosmos.h 与 rigid_body.h 不能进同一个编译单元，所以 C 宿主只包含其中一个，公式层从 Rust 调。rigid_body.h 里的 CW 与对接入口正属于这种情况。
rz-s5-li-6 = 转移是半个椭圆：2 883.09 s 是从近地点到远地点，不是一整圈。再多等 5 766.18 s 会多飞半圈，遇到的是往回落的目标器，相位整整差一个提前角。
rz-s6-title = 6. 完整程序
rz-s6-p1 = 整段飞行，一个只含 cosmos.h 的编译单元：相位等待、转移、逼近计划、刹停点火与判定。它打印相位等待的步数、两次转移冲量、转移后剩下的间距、两次逼近冲量，以及最终的距离、接近率与质量。
tn-tag = 实战教程 · 地形
tn-title = 软体与可破坏地形
tn-desc = 把字节区块建成体素地形，让软体落在上面，逐格挖出坑让它塌进去，再把挖掉的格子变成颗粒。
tn-intro = 这一章把三条真实入口接在一起：字节区块经 colliderBuilderCreateVoxelBytes 变成体素地形，软体经 softBodyVoxelBuild 从同一套字节布局长出来并用球代理和地形接触，colliderVoxelEdit 挖掉格子之后软体因为代理失去支撑而沉进坑里，被挖掉的格子还能经 softGranularLinkVoxelDig 变成颗粒体里的一粒。引擎里没有的耦合这里不写：软体挖自己的格子不会回写地形碰撞体，这两个方向不能互换。
tn-s1-title = 体素区块与它的地形碰撞体
tn-s1-p1 = 地形从一个字节数组开始：0 表示空，非零表示实心，索引是 x + size_x * (z + size_z * y)。Java 入口 colliderBuilderCreateVoxelBytes 复制整个网格，再按每轴格距和原点建出碰撞体 builder；数组至少要能放下 size_x * size_y * size_z 个字节，短了就不返回 builder 并把错误码置为 ERR_INVALID_ARGUMENT，也就是 2。
tn-s1-p2 = builder 是宿主持有的句柄：colliderBuilderBuild 把它变成内存句柄并消耗 builder，worldInsertCollider 再消耗那个内存句柄。不挂父刚体插进去的碰撞体是静态地形，永远停在建成的位置，这正是本章要的用法；要让它跟随刚体就改用 worldInsertColliderWithParent。摩擦和恢复系数设在 builder 上，不改网格本身。
tn-s1-p3 = mode 传 0 是自动选择：实心格数不超过 small_voxel_limit 时逐格生成长方体；超过之后，如果这是动态刚体，或者实心格数还没到 mesh_voxel_limit，就合并成贪心长方体；到或超过 mesh_voxel_limit 则只建表面网格。所以两个上限都传 0 时，只要区块里有一格实心就会落到表面网格上，本章因此直接传 2。四个取值与产物的对应关系见下表。
tn-s1-th1 = mode 取值
tn-s1-th2 = 建出的形状
tn-s1-r1c1 = 0，自动选择
tn-s1-r1c2 = 按实心格数和两个上限，在下面三种之间挑一个
tn-s1-r2c1 = 1，Cuboids
tn-s1-r2c2 = 每个实心格一个长方体
tn-s1-r3c1 = 2，GreedyCuboids
tn-s1-r3c2 = 合并成尽量少的轴对齐长方体，保留实心体积
tn-s1-r4c1 = 3，SurfaceMesh
tn-s1-r4c2 = 只建暴露在外的表面网格
tn-s1-p4 = voxelBuildStats 只算不建：它报告格子总数、实心格数、实际选中的模式和几何体估算，适合在生成区块之前判断代价，但它要的是本机地址，字节数组得先拷进一块本机内存。逐格编辑只对 colliderBuilderCreateVoxels 系列建出来的碰撞体可用，因为世界保留了它们的源网格，colliderVoxelEdit 就是靠这份源网格重建形状的。
tn-s2-title = 从一个字节区块长出软体
tn-s2-p1 = softBodyVoxelBuild 把同一套字节布局变成软体：每个实心格的中心放一个质点，面相邻的两个实心格之间连一根胡克弹簧，静止长度就是那一轴上的格距。于是挖掉一个格子等于删掉占用它的质点，连同它的弹簧和约束。
tn-s2-p2 = 这个入口收的是本机地址加显式长度，不是 Java 数组：长度至少要覆盖 size_x * size_y * size_z 个字节，否则调用失败。Java 侧要先把数组拷进 Arena 分配的段，再传 address()，并让这个段在调用期间保持存活。
tn-s2-p3 = pin_boundary 传 0 时每个质点都是自由的，整块会下落；传 1 会把贴着网格边界的那一圈质点钉死，用来把软结构吊在边界上。质点质量、弹簧刚度和阻尼都必须是正数：弹簧越硬、质点越轻，同样的步长越容易发散。
tn-s2-p4 = 软体本身不直接和地形碰撞体求解：softBodyEnableCollision 给每个自由质点建一个动态球代理，半径由你给，球带走该质点的质量，密度为零以免重复计质量。这些球是普通刚体，和体素地形的接触走常规窄相位，接触后的位姿再写回质点；同一个软体的球被放进各自独占的碰撞分组，所以格距小于两倍半径也不会把身体顶开。被钉住的质点没有代理。
tn-s3-title = 落地：代理球与接触读数
tn-s3-p1 = 代理球的重力缩放保持世界默认值，所以每步一次世界步进，整块就下落一点，直到那些球压在体素地形的实心格上。步长的合法区间和刚体一致，大于 0 且不超过 1 秒，越界会被拒绝并置错误码。
tn-s3-p2 = 它靠什么托住是可以读出来的：softBodyReadContactForce 按质点给出这一步的净接触向量，实现上是对该代理球所有活跃接触对的冲量求和，所以它是刚跑完那一步的读数，不是平均值。容量传 0 只返回质点总数，先探总数再分配缓冲区。
tn-s3-p3 = 包围盒和质心用 softBodyReadAabb 一次取回，三个出参都可以传空跳过；一个质点都没有的软体会返回失败，因为盒子没有定义。把最低点的 y 和地形顶面的高度对比，就能判断它是否已经压在地形上。
tn-s4-title = 挖出坑，让软体沉进去
tn-s4-p1 = 挖一格用 colliderVoxelEdit：把某个格子写成非零就是放置，写成 0 就是挖掉，碰撞体原地重建形状而句柄不变，所以宿主持有的引用一直有效。越界坐标是空操作，但仍然返回成功；格子本来就是这个状态时也不会重建。当最后一个实心格被挖掉，碰撞体会从世界里移除，句柄随之失效。
tn-s4-p2 = 一次真正的实心到空翻转还会触发另外两件事。第一件是给已链接的颗粒体在该格的世界中心生成一粒颗粒；第二件是把这次挖掘传给建造网格覆盖了这个世界格子的每个软体。两件都是尽力而为，格子没有真正改变就都不会发生。
tn-s4-p3 = 这个传播是单向的，从地形碰撞体到软体；softBodyVoxelDig 只动软体自己的网格，不会反过来改地形碰撞体。匹配用的是软体建出来时的原点和格距，不是它变形后的位姿，所以本章这块软体的建造网格在坑的上方，挖坑不会删它的质点，它是靠代理球失去支撑沉进坑里的。删掉质点之后剩余编号会前移，代理集必须重建一次。
tn-s4-th1 = 编辑入口
tn-s4-th2 = 作用
tn-s4-r1c1 = colliderVoxelEdit
tn-s4-r1c2 = 写一格，地形形状原地重建，句柄不变
tn-s4-r2c1 = colliderVoxelGet
tn-s4-r2c2 = 读一格是否实心，宿主不用自己存一份网格
tn-s4-r3c1 = colliderVoxelCellAtPoint
tn-s4-r3c2 = 把一个世界点换算成格子坐标
tn-s4-r4c1 = colliderVoxelRayPick
tn-s4-r4c2 = 对单个碰撞体投射射线，给出击中的格子和表面法线，便于求放置用的相邻格
tn-s4-r5c1 = colliderSetVoxels
tn-s4-r5c2 = 整块网格覆盖，适合区块重载
tn-s4-p4 = 要挖软体自己的格子就用 softBodyVoxelDig，坐标是它建造网格里的格子坐标；它删掉一个质点及相关的弹簧和约束，剩余编号前移，所以随后要再调一次 softBodyEnableCollision。这个入口每次都先拆掉旧的代理集合再按当前质点数重建，重复调用不会泄漏代理。
tn-s5-title = 把挖掉的格子送进颗粒体
tn-s5-p1 = softGranularCreate 建一个 DEM 颗粒体：重力是整团的加速度，后面四个接触参数分别是法向刚度、法向阻尼、库仑摩擦上限和切向阻尼。颗粒体由世界步进自动推进；每粒的位置和半径是加粒子时才定下来的，创建时那个半径只做合法性检查，不参与存储。
tn-s5-p2 = 颗粒同样不会自己穿过地形：softGranularEnableCollision 给每一粒建一个球代理，并让代理继承创建时给的那个摩擦，所以颗粒与地形之间的摩擦由这一个参数统一控制。没有打开这个耦合，挖出来的颗粒会直接穿过体素地形掉下去。
tn-s5-p3 = softGranularLinkVoxelDig 把挖掘接到颗粒上：从此每次真正的实心到空翻转都在该格的世界中心生成一粒，质量与半径由链接指定，初速度为零。链接里点名的体必须已经存在，否则调用失败且链接保持原样；颗粒的生成也是尽力而为。
tn-s5-p4 = 新生成的颗粒还没有代理，所以这一批挖格之后要再调一次 softGranularEnableCollision：它先拆掉旧集合，再按当前粒子数重建。传 -1 表示断开链接，其余参数被忽略；断开之后地形挖掘和软体塌陷都不受影响。之后用 softGranularParticleCount 和 softGranularReadParticles 就能读到坑边堆了多少粒。
tn-s6-title = 完整场景
tn-s6-p1 = 下面这个程序把上面的片段装到一起：一个 16 乘 8 乘 16 的区块只在下两层实心，一块 4 乘 4 乘 4 的软体从上方一米处落下，落地后把它正下方最上面那层格子逐格挖掉，每挖掉一格就多一粒颗粒，最后读回软体的包围盒和两个粒子总数。这些数字都是示例参数，不是引擎的默认值。
tn-s6-p2 = 顺序有要求：链接与两个耦合都要在它们点名的体已经存在之后再调用，挖坑要在世界已经步进、软体已经压在地形上之后，颗粒耦合的第二次调用要在这一批挖格之后、下一步之前。
tn-s6-p3 = 每挖掉一格只生成一粒，所以坑的大小就是颗粒的数量；不想要这些颗粒就把链接传 -1 断开即可，地形挖掘和软体的重力塌陷都不受影响。
tl-tag = 实战教程 · 时间线
tl-title = 灾害时间线沙盒：按阶段增减源
tl-desc = 一个状态机把晴朗、台风、龙卷加冰雹、火山喷发、清理串成一条可复现的时间线：阶段开始注册源、结束按 id 移除，每帧累加计数，最后只读地生成损失报告。
tl-intro = 灾害场景不是一段演出，而是一段时间。本页用一个状态机把天气、风暴、喷发和清理切成五个阶段：每个阶段开始时注册它需要的源，结束时按 id 移除；每帧把两个模块的计数累加到阶段汇总；最后只读地生成一份损失报告。所有边界都是整秒乘 60 帧，所以同一条时间线在每台机器上逐帧一致。
tl-s1-title = 1. 时间线是一张表
tl-s1-p1 = 表的每一行是一个阶段：起止秒数、这一阶段活着的源、以及调用方在阶段边界应当看到的计数行为。阶段之间没有重叠，也没有过渡帧，所以任意一帧属于且只属于一行。报告严格来说不是模拟阶段，但它也占一行，因为它是整条时间线唯一一次只读。
tl-s1-h1 = 秒
tl-s1-h2 = 阶段
tl-s1-h3 = 源
tl-s1-h4 = 计数行为
tl-s1-r1c1 = 0.0 – 9.0
tl-s1-r1c2 = 晴朗
tl-s1-r1c3 = 无
tl-s1-r1c4 = 四个计数都是 0，刚体只受重力
tl-s1-r2c1 = 9.0 – 33.0
tl-s1-r2c2 = 台风
tl-s1-r2c3 = 台风 id
tl-s1-r2c4 = 风力计数在阶段汇总上大于 0，冰雹为 0；熔岩弹与熔透为 0
tl-s1-r3c1 = 33.0 – 57.0
tl-s1-r3c2 = 龙卷穿越与冰雹
tl-s1-r3c3 = 龙卷 id、冰雹 id
tl-s1-r3c4 = 风力与冰雹计数都在阶段汇总上大于 0；熔岩弹与熔透为 0
tl-s1-r4c1 = 57.0 – 75.0
tl-s1-r4c2 = 火山喷发
tl-s1-r4c3 = 火山 id
tl-s1-r4c4 = 风力与冰雹计数回到 0；熔岩弹在阶段汇总上大于 0，熔透保持 0
tl-s1-r5c1 = 75.0 – 81.0
tl-s1-r5c2 = 清理
tl-s1-r5c3 = 无
tl-s1-r5c4 = 四个计数都回到 0，world_step 继续推进残骸
tl-s1-r6c1 = 81.0
tl-s1-r6c2 = 报告
tl-s1-r6c3 = 无
tl-s1-r6c4 = 不推进，只读一次：断裂网格、颗粒数、见证刚体的位姿、质量、状态与温度
tl-s1-p2 = 边界取整秒，因为每秒 60 帧让每个整秒都落在整数帧上：9 秒是第 540 帧，81 秒是结尾。1/60 秒也在 worldStep 允许的步长范围内，于是时间线只依赖帧号，不依赖宿主时钟。
tl-s2-title = 2. 阶段开始加，阶段结束删
tl-s2-p1 = 状态机本身没有状态：phaseAt 只看帧号，把 0 到 4860 帧切成五个模拟阶段，外加一个报告分支。真正有状态的是每个阶段开始时注册的源 id，以及每帧累加的计数。
tl-s2-p2 = enter 和 leave 是仅有的两个动作，各自一个 switch 对应表的一行：注册只在阶段开始时发生，移除只在阶段结束时发生。灾害 id 与火山 id 分属两个注册表，互不干扰；-1 表示这一阶段没有注册。移除成功的判据是返回 0，旧 id 会返回 ERR_NOT_FOUND。触发棚屋断裂的调用也放在这里，因为哪座棚屋在哪个阶段坏属于剧本，不属于物理。
tl-s2-note = 不要用 disasterClear 或 volcanoClear 结束一个阶段：它们清空整个注册表，火山那一个还会重置每个刚体的热状态。按 id 移除只动一个源，并留下 ERR_NOT_FOUND 这条可验证的边界证据。
tl-s2-p3 = 移除源不等于撤销后果：风停了，残骸还在；火山源没了，刚体上的温度记录还在。清理阶段正是留给这些后果的：没有源，世界继续步进，颗粒堆沉降，下一节的报告才有东西可读。
tl-s3-title = 3. 残骸：三个断裂网格与一个颗粒堆
tl-s3-p1 = 布景是 200 米见方的地面、一个 DEM 颗粒堆、一个见证石块和三座 1 × 1.2 × 1 米的石棚屋。每座棚屋都是一个断裂网格：Voronoi 用 8 个种子把它预切成 8 块，每块的最大半长都小于 1 米，所以断裂时全部经 granular 链接变成 DEM 颗粒，而不是 8 个独立刚体。
tl-s3-p2 = 颗粒链接是断裂路径的一部分，不是另一套系统：fractureMeshBodyTrigger 之后源刚体被移除，每块碎片在它的世界中心变成一颗颗粒，并继承源刚体的线速度。颗粒堆不是刚体，灾害和火山的刚体循环都看不到它，所以下一节的计数只统计刚体，颗粒总数要单独用 softGranularParticleCount 读。
tl-s3-p3 = 坏在哪一帧由时间线决定，而不是由应力决定：断裂网格的默认触发模式就是手动，脚本在台风、风暴、喷发三个阶段开始时各触发一座棚屋。换成应力或疲劳模式，坏在哪一帧就取决于风与接触的细节，时间表也就不再逐帧可复现。
tl-s4-title = 4. 每帧的计数与每阶段的汇总
tl-s4-p1 = 两个模块各有自己的 advance 与 apply 对，四个 out 计数都是每次调用的语义。时间线每帧都调用两个模块，即使这一阶段没有源：没有源时调用照常返回 ERR_OK 并把 0 写进计数槽，所以上一阶段的值不会残留。
tl-s4-p2 = 灾害的 out_body_count 数的是本帧吃到非零风力的动态刚体，out_impact_count 是冰雹冲量的总数；火山的 out_bomb_count 是近喷口区里投出的熔岩弹数，out_melted_count 是本次调用把剩余质量压到 5% 及以下的刚体数。四个都是 u32，Java 侧用 Integer.toUnsignedLong 累加，避免在 int 上溢出。
tl-s4-p3 = 阶段汇总在 leave 里打印一次，同时累加到全程汇总。表里的阶段汇总大于 0 指的就是这种和：单帧可以为 0，因为冰雹的期望撞击数和熔岩弹数都要随机取整，但阶段内只要源与合格刚体都在，整段的和就非零。计数在 worldStep 之后读，让计数与刚体状态描述同一帧。
tl-s5-title = 5. 只读的损失报告
tl-s5-p1 = 报告只读：三座棚屋的断裂标志、颗粒堆的颗粒数、见证石块的位姿、速度、质量与状态，以及它的热状态。断裂标志按网格 id 查询，颗粒数由 softGranularParticleCount 给出；两者都不经过刚体句柄。
tl-s5-p2 = 刚体读取有一个统一约定：句柄不再存活时，平移与线速度写零，质量返回 0，状态返回 Fixed 即 1，并在错误槽留下 ERR_NOT_FOUND 即 3；成功时状态调用会清空错误槽。所以先读值，最后读状态和错误码，才能把真正的零和读不到分开。
tl-s5-p3 = 报告最后打印全程的四个计数。见证石块的质量低于开场值，因为喷发阶段按超热成比例削掉了它的质量；温度读取返回 0 表示热状态还在——源在 75 秒被移除，但 volcanoRemove 保留每个刚体的热状态，只有 volcanoClear 才清空它。
tl-s6-title = 6. 完整的时间线程序
tl-s6-p1 = 一个程序，从创建世界到最终报告：布景、状态机、每帧两个模块、清理和只读报告。每个阶段结束时打印一行汇总，最后打印报告。
tl-s6-p2 = 改一个常数就是另一条时间线：把 ERUPTION_END 推后让喷发更久，或者整段删掉台风阶段；边界仍是整秒，报告仍然只读，计数仍按阶段结算。
nav-tutorial-terrain = 软体与地形
nav-tutorial-rendezvous = 交会对接
nav-tutorial-mars = 火星转移
nav-tutorial-timeline = 灾害时间线

ui-code-lang = 代码语言

bl-tag = // tutorial · soft bodies
bl-title = 浮起来的气球
bl-desc = soft_balloon_create 建出一个闭合、带气压的球壳：把它吹起来，让浮力托着它，加上风和一根系绳，最后放气落地；同时讲清气压与表皮之间的取舍，以及它和果冻一章里气压入口的关系。
bl-intro = 气球不是新的求解器，也不是第二种软体。一次调用铺出一张闭合的 UV 球面粒子壳，给每条边一份 XPBD compliance，并把物体切到 XPBD；从那以后它就是一个普通的软体，由 worldStep 推进。本章跟着它走完一整趟：描述符和它的上限、把表皮鼓起来的气压、读成浮力的净重力、风和系绳、让它落下来的放气，最后是一个跑完整段流程的 Java 程序。
bl-s1-title = 1. 一次调用，一张闭合壳
bl-s1-p1 = soft_balloon_create 按值接收一个 BalloonDesc：rings 和 segments 铺出 UV 球面，center 和 radius 决定位置与大小，particle_mass 是每个壳粒子的质量，edge_compliance 是每条壳边在受拉一侧共用的 XPBD compliance，pressure 是初始内压，iterations 是每个子步的 Gauss-Seidel 迭代次数。壳上一共有 rings 乘 segments 再加 2 个粒子，多出来的两个是两极。少于 2 圈、少于 3 段、迭代次数为 0、中心非有限、半径或质量非正或非有限、compliance 或气压为负或非有限、以及粒子数超过 BALLOON_MAX_PARTICLES（即 4096）的壳都会被拒绝。
bl-s1-p2 = 网格自带约束：相邻两圈之间每个四边形拆成两个三角形，每次三角形调用又把三条边登记为距离约束并去重，所以圈边、经线、每个四边形的一条对角线以及两极的辐条在建好时就已经存在。物体在插入世界之前就被切到 XPBD，用的是描述符里的迭代次数和 compliance；不像 softBodyCreate，这里没有 MassSpring 阶段要离开。气压场在 XPBD 的预测步里沿闭合壳的外向面法线施加。
bl-s1-ffm = FFM 代码块手写按值传递的 BalloonDesc。没有为它生成 FFM 包装，所以 72 字节的布局要自己写出来，再通过 FunctionDescriptor 里的 JAVA_INT、ADDRESS 和 DESC 传进去；这个块先探测 abi_supports_ffm()，然后通过 Linker、SymbolLookup 和 MemorySegment 调到 soft_balloon_create。返回值还是放在 int 里的同一个 u32 id，所以 -1 就是被拒绝。有一点值得说明：FFM 没有生成的描述符，偏移量由宿主负责，必须和 C 结构体一致。
bl-s1-p3 = 返回值是 u32 形式的稠密 SoftBodyId，失败时是 u32::MAX 并写错误槽：world 为空报 ERR_NULL_POINTER，上面的参数检查报 ERR_INVALID_ARGUMENT，粒子数超过 4096 报 ERR_CAPACITY。Java 方法返回 long，把哨兵映射成 -1，所以只在创建处检查一次负值；后面的 softBody 入口接收 int id，把这同一个 32 位值放进 int 即可。
bl-s2-title = 2. 气压顶的是表皮，不是气体定律
bl-s2-p1 = 气压的单位是力每面积。每一步求解器把 P 乘以每个相邻三角形的面积、沿外向法线求和，所以沿着整张壳累加的总外推力随表面积增大。这个力里没有体积项，背后也没有气体质量，这就是取舍的前一半。
bl-s2-p2 = 后一半是表皮。每条壳边在受拉一侧都带描述符里的 edge_compliance；compliance 越大，边越软，同一个气压要把壳撑到更大的半径才会被边张力平衡。compliance 为 0 在文档里是不可伸长的表皮，但对带气压的物体，求解器无法既保持不可伸长又让壳鼓起来，所以对不大于 1e-9 的边会给一个 0.2 Hz 的软频率。iterations 决定投影收敛得多好，不决定气球能鼓多大。
bl-s2-p3 = 这里没有 P 乘 V 等于常数这一条。P 是宿主给定的恒定力密度，不是气体量，所以除了面积项和表皮自己的边张力之外，这个值一直是宿主设定的那个。要让气压被一个会反抗的封闭体积约束住，那是果冻一章的模型：带四面体的物体再加 softBodySetVolumeConservation。soft_balloon_create 建出的壳没有四面体，volume conservation 没有为它接线，softBodyTotalVolume 对它返回 0。
bl-s2-p4 = softBodySetPressure 是运行时的气泵：大于 0 启用，等于或小于 0 关闭，softBodyClearPressure 则把场移除；两者都返回 true 或 false。用 pressure 为 0 创建出来的壳是瘪的，每一步都不花气压的开销，所以同一个物体可以先瘪着，到第一帧再泵起来。放气就是同一个调用传 0，之后边会把表皮拉回创建时记录的静止长度。
bl-s3-title = 3. 浮力就是净重力
bl-s3-p1 = 软体接口里没有专门的气球浮力入口。世界级的浮力定律属于刚体受力那条路径，而气压是内部的向外力：它把壳鼓起来，却不产生净升力，因为两侧向外的推力互相抵消。升力是重量与被排开空气的合力，接它的钩子是 softBodySetGravity：物体自己的重力向量会替换世界重力作用在自由粒子上，所以一个向上的向量就是净加速度。
bl-s3-p2 = 阿基米德给的是向量：净加速度等于 g 乘以排开空气的质量除以壳的质量，再减一；对轻壳来说这个差是正的。半径 1 米的球排开 4.18879 立方米的空气，按每立方米 1.225 千克算就是 5.131 千克，而 194 个粒子乘 0.02 千克是 3.88 千克的壳，于是 9.81 乘 5.131 除以 3.88 再减一，大约是向上 3.16 米每二次方秒。这些是本章的示例取值，真正要记住的是这个算法：先让 particle_mass 和 radius 的比值大于一，再把这个向量写一次。
bl-s3-p3 = 这个向量按物体保存，并且会一直有效。求解器一侧对软体关掉了世界重力，每一步改用这里的向量，所以创建后没动过的物体跟随世界重力，而给了向上向量的物体会一直上升，直到别的因素介入。这个向量本身不含阻力，也没有终端速度；风阻和阻尼是另外两个旋钮，系绳才是限制高度的那个。
bl-s4-title = 4. 风、阻力和系绳
bl-s4-p1 = softBodyApplyWind 给每个自由粒子装上一个恒定的风加速度，像一股侧向重力，再外加一个线性空气阻力系数：阻力等于负的质量乘 drag 乘速度，所以 drag 的单位是每秒，而且逆着粒子自己的速度，不是逆着风速。两个分量都必须有限，softBodyClearWind 把场移除。风是按物体设置的，新的设置替换旧的，不是叠加。
bl-s4-p2 = 系绳用的是软体的锚定入口：softBodyAttachParticle 把一个粒子绑到一个刚体上的世界点，这个点只在绑定时换算成刚体局部坐标一次，之后粒子刚性跟随该刚体，包括转动。最下面的极点是壳的最后一个粒子，下标是 rings 乘 segments 再加一；把固定刚体放在原点、绑定传粒子当前的世界位置，自由上升就变成了一个系留气球。softBodyDetachParticle 负责放开，已经自由的粒子也算成功，所以再调一次是安全的。
bl-s4-p3 = 两个机制会叠加：风把壳往侧面推，系绳拽住一个极点，于是壳绕着锚点倾斜、摆动，而不是被吹走。这个绑定里没有绳长也没有弹簧，它是刚性跟随，所以系绳不会伸长；想要一条有弹性的线，就把粒子锚到一个动态刚体上，而不是固定刚体。
bl-s5-title = 5. 放气与落地
bl-s5-p1 = 落地是把同样的入口反过来用。softBodySetPressure 传 0 关掉气压，softBodyClearWind 去掉风，softBodyDetachParticle 松开系绳，softBodySetGravity 传向下的向量恢复重量。softBodySetDamping 取 0（含）到 1（不含）之间的值，每一步把每个自由粒子的速度乘以一减 d，壳就会停下来而不是一直弹。边的静止长度仍然来自创建那一刻，所以放了气的壳会朝创建时的形状收，而不是收成一块皱布。
bl-s5-p2 = 地面需要两样东西：一个带半空间碰撞体的固定刚体，以及壳上的碰撞代理。softBodyEnableCollision 按给定半径给每个自由粒子建一个动态小球碰撞体并登记进世界的代理表；刚体地面推的就是这些代理。落地的判断是一次读取：softBodyReadAabb 写出最小角、最大角和质心，质心是粒子位置的平均值，所以它的 y 就是壳的高度；真正碰到地面的是最低粒子，也就是 min.y，不是质心。
bl-s5-p3 = 和软体家族的其他部分一样，这里没有按物体步进：softBodyStepMassSpring 和 softBodyStepImplicit 校验完参数就返回 ERR_UNSUPPORTED，推进整个世界的是 worldStep。上面的循环是 60 Hz 下每帧一次 worldStep；场景结束时用 softBodyDestroy 连带代理一起删掉气球。
bl-s6-title = 6. 完整程序
bl-s6-p1 = 整个程序就是一个文件：一个固定的半空间地面、一次调用建出的软体气球、读成浮力的向上净重力、带阻力的侧风、自由上升一秒后系住的底部极点、两秒的系留漂移，然后放气、松绳、恢复重量，再循环到最低粒子落地为止。每个入口都在调用处检查，所以被拒绝的调用会当场报出自己的名字，而不是稍后变成一个安静的 0。
bl-s6-p2 = 结尾的两次读取才是有用的：质心高度说明壳飞得多高，min.y 说明它到底有没有落地。具体数值取决于你选的常量，这正是上面气压和质量算法的意义：气压和 compliance 决定鼓起来多大，粒子质量和半径决定它升不升，系绳决定它的上限。
bl-s6-p3 = 整章其实只有一行组合：soft_balloon_create 是壳，气压是吹气，按物体的重力是浮力，风和锚点是漂移和系绳，放气加地面是落地。除了那一次调用，没有哪一个是气球专用的；其余入口都是果冻一章已经介绍过的软体面。
ff-tag = // 教程 · 外力场
ff-title = 世界级外力：浮力、电磁力与引力
ff-desc = 一个世界一份 ExternalForceLaw：浮力、电磁力、弹簧和点引力各带开关，对每个动态刚体生效；再加一条成对的牛顿引力定律，三个小世界把报告计数器读回来。
ff-intro = 外力是数据而不是每帧一次调用：把结构体交给 world_set_external_force_law，之后每个 world_step 都按同样的四个块算一次，world_clear_external_force_law 在下一步之前撤掉它。弹簧块也在同一个结构体里，本页只在字段表里列出。
ff-s1-title = 一个世界一份定律，四个块，一个总开关
ff-s1-lead = 结构体按值传入，字段分成四组：浮力、电磁力、弹簧和点引力。每组有自己的 Bool，总开关 enabled 决定世界是否保存这条定律：它为 0 时安装函数仍返回真，但世界不存任何定律，读取得到全零结构体。
ff-s1-col-block = 块
ff-s1-col-fields = 字段
ff-s1-col-force = 每个动态刚体受到的力
ff-s1-r1-block = 浮力
ff-s1-r1-fields = buoyancy_gravity、fluid_density、displaced_volume
ff-s1-r1-force = 负的 buoyancy_gravity 乘以流体密度乘以排水体积
ff-s1-r2-block = 电磁力
ff-s1-r2-fields = charge、electric_field、magnetic_field
ff-s1-r2-force = 电荷乘电场，再加电荷乘（速度叉乘磁场）
ff-s1-r3-block = 弹簧
ff-s1-r3-fields = spring_anchor、spring_stiffness、spring_damping
ff-s1-r3-force = 负的刚度乘位移，再减去阻尼乘速度
ff-s1-r4-block = 点引力
ff-s1-r4-fields = gravity_source、gravitational_parameter
ff-s1-r4-force = 指向固定源点的 GM 乘刚体质量除以距离平方
ff-s1-valid = 安装时校验一次：所有向量与标量必须有限，fluid_density、displaced_volume、spring_stiffness、spring_damping、gravitational_parameter 不得为负，charge 可以为负。被拒绝的输入返回假或 0，并把 ERR_INVALID_ARGUMENT 写进错误槽。
ff-s1-read = 读取用 world_get_external_force_law，它把安装的定律复制出来；被清空或从未设置的世界读回全零。这与碰撞掩码不同：外力定律的每个字段都可读回。
ff-s1-limit = 这是世界级 API。头文件里没有逐刚体的外力安装函数或开关，也没有逐刚体的电荷、排水体积、弹簧参数：一个世界一份定律，所有动态刚体共享同一组数值。
ff-s2-title = 浮力：浮起来的箱子
ff-s2-lead = 浮力块只要两个标量，流体密度和排水体积，再借一个重力向量定方向。力是负的 buoyancy_gravity 乘以两者之积，所以把 buoyancy_gravity 设成世界重力就得到向上的推力。
ff-s2-mass = 箱子的质量来自碰撞体：1 立方米、500 千克每立方米的碰撞体是 500 千克，重 4905 牛顿；排水 1 立方米水得到 9810 牛顿浮力，净力向上 4905 牛顿。质量与排水体积互不相干，两个数字都是场景数据。
ff-s2-scope = 逐刚体的参与方式只有一种：刚体必须是动态的。定律遍历世界里的动态刚体，给每一个都加上同样的力；固定刚体和运动学刚体完全不参与。想让某个刚体不受力，只能让它不是动态的。
ff-s2-limit = 定律不知道水面：排水体积是一个常数，没有浸没比例，也没有深度。箱子会一直向上加速，除非宿主按自己的水面把 displaced_volume 调小，或者把定律清掉；把碰撞体密度设成和流体一样时，浮力与重量正好相消。
ff-s3-title = 电磁力：转弯的带电粒子
ff-s3-lead = 电磁块同样是一组世界级参数：电荷、电场和磁场。每一步对每个动态刚体算一次 电荷乘电场 加 电荷乘（速度叉乘磁场），速度取这一步开始时的线速度。
ff-s3-bend = 沿正 x 的电场给粒子一个沿 x 的加速度，沿正 z 的磁场把速度往负 y 掰：磁力垂直于速度，只改方向不改速率，于是轨迹在 xy 平面里弯成曲线，同时被电场推着向前。
ff-s3-mass = 质量还是来自碰撞体：半径 0.05 米、密度 500 的球是 0.26 千克。电场 2 伏每米给出约 7.6 米每二次方秒，磁场 5 特斯拉在 1 米每秒时给出约 19 米每二次方秒的转向分量。
ff-s3-limit = 电荷属于世界而不是刚体：同一个世界里所有动态刚体带同样的电荷，正负也只由这一个数决定。要让两种电荷同场运动，只能开两个世界，或改用逐刚体的加法力。
ff-s4-title = 成对牛顿引力：自己聚拢的云团
ff-s4-lead = 成对引力不属于 ExternalForceLaw：它的结构体是 NewtonGravityLaw，入口是 world_set_newton_gravity_law，同样世界级、同样带 enabled。四个字段是引力常数、最小距离、最大距离和开关。
ff-s4-pair = 每一对动态刚体按 引力常数乘两个质量除以距离平方 相互吸引，只在上三角算一次，另一半按牛顿第三定律对称写入。最小距离给分母兜底，最大距离为 0 表示不截断。头文件建议真实引力用 6.67430e-11，游戏尺度可以放大。
ff-s4-mass = 两个质量都是碰撞体算出的质量。只用 additional_mass 而没有碰撞体的刚体质量报 0，既不被吸引也不吸引别人；这是 mps-core 交互模块写在文档里的已知限制。
ff-s4-limit = 这是直接的上三角 O(n 平方) 循环，超过一千个刚体才值得换成 Barnes-Hut 一类近似。两条定律可以同时装在一个世界里，各管各的力，互不覆盖。
ff-s5-title = 读回报告计数器
ff-s5-lead = world_get_custom_physics_report 复制上一步的 CustomPhysicsReport。只有一个入口，没有逐力类型的细分查询，六个字段就是全部可读面。
ff-s5-col-field = 字段
ff-s5-col-meaning = 含义
ff-s5-r1-meaning = 所有力类型各自刚体数之和，有东西生效时至少为 1
ff-s5-r2-meaning = 空气阻力作用到的刚体数
ff-s5-r3-meaning = 外力各类型里最大的那个刚体数，不是去重总数
ff-s5-r4-meaning = 这一步记录下来的所有力之和；世界重力不在这里，它由求解器独立施加
ff-s5-r5-meaning = 空气阻力的合力
ff-s5-r6-meaning = 这一步的最大雷诺数
ff-s5-count = external_force_body_count 取各类型刚体数的最大值，所以同一个刚体同时受浮力和电磁力时它仍然是 1，而不是 2。要判断有几个刚体受力看这个字段，不要当总和用。
ff-s5-stale = 报告只在这一步至少有一条贡献时被替换，否则保留上一步的数字；撤掉定律后的第一次读取可能还是旧值。
ff-s5-arena = 共享内存模式把同一份数字镜像到 ForceSummary：偏移 0 是最大雷诺数，8 到 32 是外力三分量，32 到 56 是阻力三分量，56 是阻力刚体数，60 是外力刚体数。
ff-s5-jni = JVM 宿主读不到这些计数器：mps-jni 为 worldSetExternalForceLaw、worldClearExternalForceLaw 和 worldSetNewtonGravityLaw 导出了绑定，但没有报告读取，也没有外力定律的读取函数。需要计数器的 Java 宿主走 C ABI 或下面的 FFM 路径。
ff-s6-title = 同一场景：C、Java 21、Java 25 与 Rust
ff-s6-lead = 三个世界，各装一个块：水箱里的箱子、真空里的带电粒子、三个球的引力云团。C 和 FFM 版本把三个世界的报告都读回来，JNI 版本停在位置输出。
ff-s6-c = 三个世界用同一段循环推进，一百二十次步进等于两秒；报告在循环之后每个世界读一次。
ff-s6-jni = Java 版把二十七个参数的安装函数包成一个小助手，参数顺序和 JNI 声明一致；它不读报告，因为 MPSNative 没有那个入口。位置用 rigidBodyGetTranslationOut 从 Arena 里的二十四字节读回。
ff-s6-ffm = FFM 版先调 abi_supports_ffm 确认探针库可用，再用 Linker.nativeLinker 和 SymbolLookup.loaderLookup 找符号。结构体按值传入，所以 ExternalForceLaw、NewtonGravityLaw 和报告都用 MemoryLayout 描述；探针库静态链接 mps-core，世界入口作为 rlib 再导出出现在同一张导出表里。
hr-tag = 实战教程 · 头发
hr-title = 头发：200 根发丝的风场，重力关掉再打开
hr-desc = 把头发当成发丝软体系统来建：一次描述 200 根发丝的根部与方向，build 出 200 个软体，一根发丝就是一条链；用风场与重力比例做出定形与落下两个阶段，最后按发丝取回软体 id 读出粒子。
hr-intro = 头发本身没有新的求解器。一个头发系统只是软体之上的一层记录：每根发丝是一个软体，由一串点质量与相邻点之间的弹簧组成；系统负责一次建出 200 个这样的软体、把它们绑在头刚体上，并把一个风场与一个重力比例同时推给全部发丝。本页按 C 接口逐步搭出这个系统，再给出 C、JNI 与 FFM 三个完整版本。
hr-s1-title = 1 · 一根发丝就是一份 96 字节的描述
hr-s1-p1 = HairStrandDesc 有八个字段，全部在 local 空间描述一根发丝：root_local 是根部在头刚体局部空间里的位置，direction 是生长方向（内部会再归一化一次），segment_count 是段数，length 是整根长度，segment_radius 是每段半径，stiffness 与 damping 是链上弹簧的参数，density 是材料密度。
hr-s1-p2 = hair_system_create 一次校验全部描述符：root_local 与 direction 必须有限，segment_count 在 1 到 64 之间，length、segment_radius、density 必须大于零，stiffness 与 damping 不得为负。strand_count 必须在 1 到 512 之间，strands 指针不能为空，attached_body 必须在世界里存在。任一条件不满足时返回 u32::MAX，原因写在 last_error_code 里。
hr-s1-p3 = 返回的 id 是稳定 id：从 0 开始单调递增，删掉之后也不会被复用，所以陈旧的 id 不会指向另一个头发系统。注意 0 是合法 id，只有 u32::MAX 表示失败。stiffness 传 0 不等于没有弹簧，build 会把它换成 k = 1e3；damping 头文件写 0 到 1，实际只拒绝负数，没有上限检查。
hr-s1-p4 = 描述符数组就是一块紧凑内存，每项 96 字节：root_local 在 0，direction 在 24，segment_count 在 48，length 在 56，segment_radius 在 64，stiffness 在 72，damping 在 80，density 在 88。200 根正好 19,200 字节，一次调用就交给引擎。
hr-s2-title = 2 · build：几何、质量与头部的耦合
hr-s2-p1 = create 只记录描述符，不发几何。hair_system_build 才真正实例化：每根发丝生成 segment_count + 1 个粒子，段长是 length 除以段数，相邻粒子之间加一条弹簧；节点质量由密度与圆柱体积算出，即 density 乘 PI 乘半径平方乘段长。整个构建只做一次，第二次调用返回 false 并以 5（不支持）报错，要重建就 remove 之后重新 create。最后一点值得知道：当前只有一条求解路径（world_step 里的上游 XPBD 求解），它按边的两个端点与静止长度建边，不会把弹簧常数读回求解器，所以 stiffness 与 damping 描述的是链怎么搭，而不是一个能直接调出不同手感的旋钮。
hr-s2-p2 = 头部耦合只有一条通道：build 取当前头部位姿，把 root_local 变换到世界空间，再把第 0 号粒子绑定到头刚体上。之后每一步求解前，这个根粒子都会被写回头部位姿，所以头发跟着头走。方向不受头部位姿影响：direction 会被归一化，但不会被头部的旋转矩阵变换，因此头部在 build 时若不是单位旋转，发丝的初始方向实际上仍是世界方向。想省掉这个歧义，就在头部无旋转、位置就是你想要的位置时 build。
hr-s2-th1 = 项目
hr-s2-th2 = build 写入的内容
hr-s2-r1c1 = 粒子
hr-s2-r1c2 = 每根 segment_count + 1 个，沿 direction 以段长等距排开，根部取世界空间位置。
hr-s2-r2c1 = 质量
hr-s2-r2c2 = 每个节点的质量由 density 与圆柱体积算出；同一根发丝里每个节点质量相同，所以它是材料参数，不是逐节点的调节量。
hr-s2-r3c1 = 边
hr-s2-r3c2 = 相邻粒子之间一条弹簧，共段数条，刚度取描述符的 stiffness，为 0 时换成 1e3。
hr-s2-r4c1 = 环境
hr-s2-r4c2 = 当时存下的风场（加速度加固定的 0.1 每秒线性阻力），以及世界重力乘上重力比例。
hr-s2-r5c1 = 根部
hr-s2-r5c2 = 第 0 号粒子绑定到头刚体，每步被写回头部位姿；力不会反传回头部，头发不会把头往后拽。
hr-s2-r6c1 = 碰撞
hr-s2-r6c2 = 不生成碰撞代理，也不开自碰撞与互碰撞，所以发丝不与头部碰撞体碰撞，也不与彼此碰撞。
hr-s2-p3 = 最后一行最容易被误解：attached_body 与它的碰撞体不是同一件事。头发跟的是刚体的位姿，头部的球碰撞体是给世界其余部分用的；删掉那个碰撞体，头发不会变。软体这边有一条独立的碰撞代理机制（soft_body_enable_collision），但 hair_system_build 不会去开它，头发系统也没有任何接口可以开。
hr-s3-title = 3 · 200 根发丝的代价
hr-s3-p1 = 成本先看结构，再看每帧。200 根、每根 16 段，就是 200 个软体、3,400 个粒子、3,200 条弹簧：发丝数乘段数决定全部工作量。两个上限都在 create 里：每个系统最多 512 根，每根最多 64 段，所以 200 乘 16 用掉株数上限的约 39%、段数上限的 25%。
hr-s3-p2 = 每帧的开销落在 world_step 里，没有按发丝的求解入口：世界里的每个软体都由同一次求解推进，而每根发丝都是一个独立软体，各自带一份状态与一个上游镜像。所以固定开销按株数走、可变开销按株数乘段数走；同样 3,400 个粒子，分成 200 株就比合成一个软体贵得多，短而多永远比长而少贵。
hr-s3-p3 = 读回同样按株计费：要渲染全部 200 根，每帧就要 200 次 hair_system_strand_soft_body 加 200 次 soft_body_read_particles。这个接口没有批量版本，所以按可见性裁剪、或者只在需要时读，比每帧全读更划算。真正便宜的一次性开销是描述符数组：19,200 字节，只传一次。
hr-s4-title = 4 · 风场与重力比例：先定形，再落下
hr-s4-p1 = 风是一个加速度向量，单位是米每二次方秒，作用在每个自由粒子上，像一股横向的重力；同时引擎给每个粒子一个固定的线性阻力 0.1 每秒（F 等于 m 乘风加速度减去 m 乘 0.1 乘速度），这个系数不在接口上，改不了。根粒子被头部位姿固定，所以风只吹动其余粒子。
hr-s4-p2 = 重力不是逐发丝的向量，而是一个比例：每根发丝的重力等于世界重力乘上这个比例，create 之后默认 1。set 调用每次都用当前世界重力重新推导一遍，所以 0 是真的关掉重力，1 是真的恢复；负数与非有限值被拒绝并报 2。两个设置都可以在 build 之前调用：值先存进系统，build 时再写进每根发丝。
hr-s4-p3 = 本页的两个阶段就靠这个比例：先把比例设为 0，头发在风里被吹成想要的样子而不下落，这就是定形；再把比例设回 1，发丝从定形姿态落下来，读回的发梢高度会明显下降。注意风一直开着：落下的同时风还在推，所以最终姿态是重力与风的平衡，不是纯下垂。
hr-s5-title = 5 · 读回：发丝到软体的那条链
hr-s5-p1 = 渲染需要的不是发丝描述符，而是粒子。hair_system_strand_soft_body 按序号返回一根发丝背后的软体 id，只在 build 之后有效；序号越界或 id 未知时返回 u32::MAX（Java 侧是 -1）。这个 id 就是世界里软体集合的 id，所以所有 soft_body_* 读接口都认它：粒子、边、应变都能读。
hr-s5-p2 = 粒子数是确定的：段数加一，第 0 号是根部，最后一号是发梢。所以不必像布料那样先探总数再分配，一次按段数分配就够；读回时把逆质量指针传空即可，只需要位置。位置是 24 字节一个的 Vec3，最后一个粒子的 y 就是发梢高度，也是本页比较两个阶段的那个数。
hr-s6-title = 6 · 完整场景：C、Java 21、Java 25 与 Rust
hr-s6-p1 = 下面是同一个场景的三个版本：固定头部加球碰撞体、200 根发丝、先定形后落下，最后打印两个阶段的平均发梢高度。三个版本的数值、调用顺序与注释都一致，差别只在绑定方式。头发这三条路都通，所以这一组没有省略的标签页：C 直接调头文件，JNI 与 FFM 各自绑定同一批 C 符号。
hr-s6-p2 = C 版本直接调头文件里的名字，Bool 是一个单字节结构体，所以成功判断写 ._0，错误码用 last_error_code 读。JNI 版本用 MPSNative 的静态导入：hairSystemCreate 返回 long，但它把 C 的 id 走的是句柄辅助函数，id 0 会以 -1 的形式到达，所以示例里 -1 被当作合法的 id 0，只有 0xFFFFFFFF 才是 C 的失败值。FFM 版本用 Linker、SymbolLookup 与 MemorySegment，先调 abi_supports_ffm 确认这份库带的是纯 extern C 表面，再按名字绑定同一个 hair_system_create，id 0 与 u32::MAX 都按 C 的原值到达。
hr-s6-p3 = 三个版本最后都调用 hair_system_remove：它删除系统与全部 200 个发丝软体，头刚体与它的碰撞体保留。如果只想换发型，remove 再 create 是唯一的重建路径，因为对已建好的系统再调一次 build 会以 5 拒绝。
rk-tag = 实战教程 · 绳结
rk-title = 绳结：拓扑输入、股索引与打滑测量
rk-desc = 用 rope_knot_create 建出绳结系统，用 rope_knot_build 生成每股软体与碰撞代理，打一个过手结和一个称人结，收紧、加上风载荷，再按股读回粒子位置与应变，测量它到底有没有打滑。
rk-intro = 绳结是绳索的拓扑层：一个 knot id 背后是一到多个软体，每个软体是一条粒子链，相邻粒子之间是 XPBD 距离约束。本页分四步：先看 pattern 与描述参数，再看 build 实际生成多少点、每个点多少质量，然后按股索引取到软体 id 做读回，最后握住一端、加上风载荷，用三个读数判断结是收紧了还是被拉开了。
rk-s1-title = 1 · 拓扑输入：五个 pattern 与七个描述参数
rk-s1-p1 = rope_knot_create 只建系统、不建几何：它接收 pattern、strand_count、control_points 与四个物理参数，返回一个稳定的 knot id；失败返回 u32::MAX，原因写在 last_error_code（Java 侧是 abiLastErrorCode）里。pattern 是标签：0 过手结、1 八字结、2 方辫、3 圆辫、4 自定义，其他值一律 ERR_INVALID_ARGUMENT。strand_count 必须落在 1 到 16 之间，越界是 ERR_CAPACITY；它不是几何，只有辫子会用到它。
rk-s1-p2 = 没有 bowline 这个 pattern：枚举只有上面五个值。称人结要用 4（自定义）把折线点传进去：自定义要求 control_points 非空、点数不超过 256（超过是 ERR_CAPACITY）、每个点有限，否则 ERR_INVALID_ARGUMENT。下面这段既是过手结的 create，也是一个 17 点称人结的 create —— 站立段、小环，以及从小环穿回去的绳尾，都在这些点里。
rk-s1-p3 = 四个物理参数都在 create 时校验：radius 必须有限且大于零，它就是碰撞代理球的半径；stiffness 必须有限且不小于零，build 时变成柔度 1/stiffness，取零则用 1e-4；self_friction 必须有限且不小于零，最后写到每个代理碰撞体上；density 必须有限且大于零，build 时决定粒子质量。任何一个不合法都返回 u32::MAX，系统不会被创建。
rk-s1-p4 = start 与 end 不在这里：create 只存描述，几何是 build 的事，所以同一个 id 可以先生成、后定位。
rk-s2-title = 2 · build：几何是程序生成的点序列
rk-s2-p1 = rope_knot_build(world, id, start, end) 把 start → end 当作跨距：过手结在这条跨距上放 24 个点，沿一个垂直方向做一整圈正弦扭转，振幅就是 radius；八字结放 32 个点、两圈；方辫与圆辫在跨距上绕螺旋，每股 20 个点、4 圈，相位按 strand_count 平分；自定义 pattern 直接用 control_points，跨距不参与形状。
rk-s2-p2 = 跨距仍然会被校验：长度小于 1e-9 直接 ERR_INVALID_ARGUMENT，而且这个检查在 pattern 分支之前，所以自定义绳结也必须给一个非退化的跨距。每条股至少要两个点，否则 build 以 ERR_INVALID_ARGUMENT 拒绝（点太少）。已经 build 过的 id 再 build 一次是 ERR_UNSUPPORTED，未知 id 是 ERR_NOT_FOUND，非有限的端点也是 ERR_INVALID_ARGUMENT。
rk-s2-p3 = 每个点都是自由粒子，质量由密度算出：density × π × radius² × spacing，spacing 是跨距长度除以（点数 − 1）；辫子按 20 个点算，所以是跨距除以 19。自定义 pattern 用的是跨距长度而不是折线自己的长度 —— 要改每个点的重量，改的是跨距或 density。每股软体带一套 XPBD 参数：8 轮迭代，柔度就是上面那个倒数。
rk-s2-p4 = build 同时打开碰撞耦合：每个自由粒子都得到一个半径 radius 的动态球代理，代理的摩擦系数被改成 self_friction。同一个软体的粒子之间不碰撞（每个软体分到一个碰撞分组位，并过滤掉自己那一位），所以一条股自己的段与段永远不会接触，只有不同股之间才接触。这一条决定了下面能不能挂住。
rk-s3-title = 3 · 股索引：一个 id 背后有几个软体
rk-s3-p1 = rope_knot_strand_soft_body(world, id, strand_index) 把股索引换成软体 id：过手结、八字结与自定义 pattern 只有一条股，索引只能是 0；方辫与圆辫每股一个软体，索引是 0 到 strand_count − 1，顺序就是创建顺序。索引越界，或者系统还没 build（此时股表是空的），都返回 u32::MAX 并置 ERR_INVALID_ARGUMENT；系统本身不存在则是 ERR_NOT_FOUND。
rk-s3-p2 = 返回的数字就是软体的 dense id，soft_body_* 系列直接收它，于是每一股都能单独读、单独给重力、单独挂到刚体上。两个读回都是两步式：out_pos 传空指针时 soft_body_read_particles 仍然返回粒子总数，按总数分配再读一次；soft_body_read_stress 同样先问总数，再按容量写每条边的应变 (当前长度 − 静止长度) / 静止长度。
rk-s3-p3 = 股索引的顺序值得记住：build 先按 pattern 生成折线列表，再按列表顺序逐个插入软体，所以辫子的第 i 股就是索引 i。拆除时 rope_knot_remove 先删代理、再删软体，之后所有股索引都不再有效。
rk-s4-title = 4 · 收紧、加载与打滑的度量
rk-s4-p1 = 绳结没有 pin 参数：每个粒子都是自由的，所以钉住一端要自己做。建一个 fixed 刚体放在第一个粒子的位置，再用 soft_body_attach_particle 把 0 号粒子挂上去：挂上的粒子每步按刚体的位姿被驱动，这一端就被真正握住，其余粒子照常自由。
rk-s4-p2 = 载荷是风，不是点力：rope_knot_set_wind 把向量存进系统，并对每条股调用 apply_wind(accel, 0)，也就是给每个自由粒子一个恒定加速度（F = m·a − m·drag·v，这里 drag 为 0）。build 会对它新建的股重新施加已存的风，所以先设风、后 build 也不会丢。风是场，配合握住一端才像一次拉力测试。
rk-s4-p3 = 打滑用三个数判断，全部来自读回：reach 是绳尾到被握住那端的直线距离；bulge 是离这条端点连线最远的粒子距离，也就是结的圈还在不在；peak strain 是最大的边应变，也就是绳本身被拉长了多少。读法：reach 与 peak strain 收敛说明载荷走的是弹性；bulge 掉到接近零而应变还在，说明结被拉开了。
rk-s4-p4 = 单股的过手结与称人结都只有一条软体，而一条股自己的粒子互相不碰撞，所以站立段与绳尾之间没有任何可以摩擦的接触；读数如果显示 bulge 收敛到零，那就是结在物理上真的松开了。要让绳结咬住，至少需要两个软体：用辫子，或者把站立段与绳尾拆成两个自定义绳结系统让它们互相接触 —— 只有不同软体之间才有接触，摩擦系数就是 self_friction。
rk-s5-title = 5 · 成本与拆除
rk-s5-p1 = 成本可以直接数出来：过手结 1 个软体、24 个粒子、23 条距离约束、24 个代理；八字结是 32 / 31 / 32；每股辫子 20 个粒子、19 条边、20 个代理，几股就乘几；自定义 pattern 的粒子数就是 control_points 的个数，上限 256，边数是点数 − 1。代理是真正的动态刚体加球碰撞体，会进宽相，所以绳结真正的开销在代理上，不在距离约束上。
rk-s5-p2 = 求解成本在每股上固定：8 轮 Gauss-Seidel 投影，由 world_step 在世界步里对每个软体执行；这个 8 不能通过绳结 API 改，它是 build 写进软体求解器的。粒子质量在 build 时算好，之后加风、换摩擦都不会改变质量。
rk-s5-p3 = 拆除只有一条路：rope_knot_remove 先摘掉代理刚体与碰撞体，再删软体；对同一个 id 再删一次是 ERR_NOT_FOUND，未知 id 也一样。剩下的交给 world_destroy。
rk-s6-title = 6 · 完整程序：C、Java 21、Java 25 与 Rust
rk-s6-p1 = 三个版本做同一件事：建世界、建一个过手结、build、取 0 号股、把 0 号粒子挂到固定刚体上、设风、步 240 帧、读回并打印 reach / bulge / peak strain。C 用生成头文件里的名字；JNI 走 org.polaris2023.mps.MPSNative 的 camelCase 名字；FFM 没有包装层，用 Linker 直接查 C 名字。
rk-s6-p2 = JNI 的返回值有一处要小心：ropeKnotCreate 把 id 通过 handle 失败映射返回，所以 u32::MAX（失败）到 Java 是 4294967295，而 0 号系统（世界里的第一条绳结）反而是 -1。判失败要看 abiLastErrorCode()（成功会清零），不要看符号；int 参数那一侧会把负数按 0 处理，所以第一条绳结按 -1 传回去仍然落到 0 号，能跑，但别把符号当契约。
rk-s6-p3 = FFM 侧没有 ropeKnot* 这样的名字：能查的就是 rope_knot_create 这些 C 符号，外加 abi_supports_ffm() 这个探针（返回 struct Bool，占一个字节）。这段代码先查探针，再逐个 find 符号，缺哪个导出就在异常里报哪个名字；Vec3 按值传，所以参数表里是 24 字节的 struct layout，而不是三个分开的 double。FFM 拿到的 id 是原始 u32：0 号是合法的 0，失败才是 -1。
sv-tag = 实战教程 · 伺服刚体
sv-title = 伺服刚体：位置云台与速度轮
sv-desc = 把一个刚体交给 PD 或 PID 控制器：servo_body_create 建出它、四个目标入口指向它、每步一次 servo_body_update 驱动它，以及目标挪动之后真正发生的事。
sv-intro = 伺服刚体是第六种刚体：它不靠力，而靠写速度把一个动态刚体推向目标。本页从一个创建调用走到一个完整场景，一个用位置目标悬停的云台，一个用角速度目标自转的轮子，以及目标每秒挪一次时会发生什么。这里出现的每个 C 入口都由生成的 rigid_body.h 声明，每个 Java 名字都由 mps-jni 导出。
sv-s1-title = 建出来，然后给它四个目标
sv-s1-p1 = servo_body_create 一次做三件事：插入一个动态刚体、给它挂一个碰撞体、再登记一个 PD 或 PID 控制器。此后所有入口都只按 id 找这个控制器，刚体本身仍旧是普通刚体，重力、接触、休眠都照常作用在它身上。
sv-s1-cap = 头文件里伺服刚体的十个入口。
sv-s1-p2 = 创建失败返回 u32::MAX，原因留在 last_error_code；负的或非有限的增益一律拒绝，形状参数也要有限。成功的 id 是密集编号，世界里的第一个伺服刚体拿到 0，而 0 是合法 id。
sv-s1-tab1-h1 = 参数
sv-s1-tab1-h2 = 含义
sv-s1-tab1-h3 = 接受的值
sv-s1-tab1-r1c1 = shape
sv-s1-tab1-r1c2 = 形状描述符，与碰撞体构建器同一个：Cuboid 读 a、b、c 三个半长，Cylinder 读 a 为半高、b 为半径
sv-s1-tab1-r1c3 = 参数有限，形状需要的分量必须为正
sv-s1-tab1-r2c1 = translation
sv-s1-tab1-r2c2 = 初始世界位置，同时也是第一个位置目标
sv-s1-tab1-r2c3 = 有限
sv-s1-tab1-r3c1 = kp
sv-s1-tab1-r3c2 = 比例增益，作用在每一根轴上
sv-s1-tab1-r3c3 = 有限且不小于 0
sv-s1-tab1-r4c1 = kd
sv-s1-tab1-r4c2 = 微分增益，作用在每一根轴上
sv-s1-tab1-r4c3 = 有限且不小于 0
sv-s1-tab1-r5c1 = ki
sv-s1-tab1-r5c2 = 积分增益：0 选纯 PD 控制器，大于 0 选完整的 PID 控制器
sv-s1-tab1-r5c3 = 有限且不小于 0
sv-s1-tab1-r6c1 = axes
sv-s1-tab1-r6c2 = 控制器作用的轴位掩码：1 LinX、2 LinY、4 LinZ、8 AngX、16 AngY、32 AngZ；0 表示全部
sv-s1-tab1-r6c3 = u8，高位被截断
sv-s1-p3 = 四个 setter 全部返回 Bool，全部只写目标，不碰刚体：不施力、不移动、也不唤醒。参数都是世界坐标，四元数按 i、j、k、w 的顺序传入。
sv-s1-tab2-h1 = C 入口
sv-s1-tab2-h2 = MPSNative 入口
sv-s1-tab2-h3 = 它驱动什么
sv-s1-tab2-r1c1 = servo_body_set_target_position
sv-s1-tab2-r1c2 = servoBodySetTargetPosition
sv-s1-tab2-r1c3 = 位置项：刚体被拉向这个世界点
sv-s1-tab2-r2c1 = servo_body_set_target_rotation
sv-s1-tab2-r2c2 = servoBodySetTargetRotation
sv-s1-tab2-r2c3 = 姿态项：要到达的世界姿态，零四元数被拒绝
sv-s1-tab2-r3c1 = servo_body_set_target_velocity
sv-s1-tab2-r3c2 = servoBodySetTargetVelocity
sv-s1-tab2-r3c3 = 速度项：世界空间的线速度参考
sv-s1-tab2-r4c1 = servo_body_set_target_angular_velocity
sv-s1-tab2-r4c2 = servoBodySetTargetAngularVelocity
sv-s1-tab2-r4c3 = 速度项：世界空间的角速度参考，轮子就吃这一个
sv-s1-p4 = 校验在四个入口上一致：未知 id 报 ERR_NOT_FOUND，NaN 或非有限值报 ERR_INVALID_ARGUMENT。除此之外不做范围限制，任何有限的目标都会被收下，包括一秒之后才该到的那个。
sv-s1-p5 = 默认值本身带有含义。位置目标等于初始位置，旋转目标是单位四元数，线速度与角速度目标都是零。所以只想要速度伺服的轮子必须把 kp 设为 0：kp 同时喂线性和角度两个位置项，只要 kp 不为 0，轮子就会被拽回出生位姿，转不起来。
sv-s2-title = 每一步的那一次调用
sv-s2-p1 = servo_body_update 不推进世界。它读上一次 world_step 留下的位姿和速度，算出速度修正，把它加到刚体当前速度上，然后返回。刚体在这一刻不会移动，下一次 world_step 才把新速度积分成位移。
sv-s2-cap = 顺序与唤醒。
sv-s2-p2 = 顺序决定一个 dt 的相位。放在 world_step 之后，修正作用在下一步，读数比修正是晚一步的；放在之前，修正被正在预测的那一步积分掉，相位少一个 dt。两种都支持，但不要中途换：换顺序等于换了相位，增益得重调。
sv-s2-p3 = 目标移动时没有任何平滑。目标跳多远，修正就有多大：kp 60、dt 1/60 时 kp 乘 dt 等于 1，位置误差一步就被吃干净；目标一跳 0.25 m，控制器就要求 15 m/s。这里没有力预算，也没有速度上限，所以目标可以比任何执行器都跳得更狠，代价是加速度和穿透。
sv-s2-p4 = 休眠得自己处理。setter 与 update 都不唤醒刚体，静止足够久的伺服刚体会被置为休眠，而休眠刚体不参与积分：update 照旧返回 TRUE，写进去的速度被下一步忽略。用 servo_body_get_rigid_body_handle 拿到打包句柄，再调 rigid_body_wake_up，新目标才会生效。
sv-s2-p5 = 读回只有三个入口：平移、线速度、以及底层刚体的打包句柄。没有读角速度的入口，也没有读当前目标的入口；姿态与角速度只能通过句柄走通用的 rigid_body_* 入口去读。
sv-s3-title = 增益与稳定性
sv-s3-p1 = kp 的单位是 1/s：它把米变成米每秒。kd 无量纲：它把速度误差变成速度。ki 把位姿误差按 dt 累积，所以它带着 1/s² 的量纲。三个都作用在每一根轴上，axes 位域只屏蔽轴，不提供逐轴增益。
sv-s3-cap = 一次 update 的形状。
sv-s3-p2 = 修正是加到现有速度上的，不是赋上去的，所以 kd 的含义是删掉多少速度误差：kd 等于 1，一步删干净；小于 1，留下残余；大于 1，残余翻号。位置项同理：kp 乘 dt 是每步消掉的误差比例，60 在 60 Hz 下正好是 1，误差一步归零，看上去像瞬移。
sv-s3-p3 = ki 大于 0 会累积位姿误差，而表面里没有清零积分的入口：被挡住的目标只会让积分越攒越大，这就是 windup，只能销毁重建。增益本身也在创建时固定，没有任何入口能改 kp、kd 或 ki。
sv-s3-p4 = 碰撞照常发生。伺服刚体是普通动态刚体，world_step 里照样解接触；速度被覆写不等于无敌，一个很大的 kp 会让它顶着墙抖，因为每一步的接触约束都会把速度再改一次，下一次 update 又把速度改回去。
sv-s4-title = 伺服刚体还是关节马达
sv-s4-p1 = 两者都能把机构推向目标，但站在不同的层：一个在求解器里，一个在求解器外面。
sv-s4-tab1-h1 = 方面
sv-s4-tab1-h2 = 关节马达
sv-s4-tab1-h3 = 伺服刚体
sv-s4-tab1-r1c1 = 作用对象
sv-s4-tab1-r1c2 = 两个刚体之间的一个关节坐标
sv-s4-tab1-r1c3 = 一个完整的动态刚体，不需要第二个刚体
sv-s4-tab1-r2c1 = 怎么配置
sv-s4-tab1-r2c2 = 目标、刚度、阻尼，加上一个最大力
sv-s4-tab1-r2c3 = 创建时的 kp、kd、ki，没有最大力这一项
sv-s4-tab1-r3c1 = 力从哪来
sv-s4-tab1-r3c2 = 求解器里的弹簧约束行，被最大力截住
sv-s4-tab1-r3c3 = 每次 update 写一次速度，不受任何力预算限制
sv-s4-tab1-r4c1 = 什么时候生效
sv-s4-tab1-r4c2 = 每次 world_step 自动生效
sv-s4-tab1-r4c3 = 只有调用 servo_body_update 时
sv-s4-tab1-r5c1 = 怎么拆掉
sv-s4-tab1-r5c2 = world_remove_impulse_joint
sv-s4-tab1-r5c3 = servo_body_destroy，连刚体和碰撞体一起
sv-s4-p3 = 所以：要一个会被负载顶住的执行器，用关节马达，最大力就是它的物理上限；要一个必须到达或必须保持某个速度的物体，用伺服刚体，它花的是速度而不是力，代价是没有力预算。云台能把一块板悬在空中，不是因为它撑住了重力，而是因为它每步把重力加上去的那点速度又删掉了。
sv-s5-title = 工作场景：云台与轮子
sv-s5-p1 = 同一个场景四种写法。世界有重力，云台是被位置目标悬住的板，每秒换一个目标点；轮子是被角速度目标驱动的圆柱，绕自身轴自转。两者由同一个创建入口造出，区别只在增益和目标。
sv-s5-p2 = C 与 JNI 的十个入口一一对应，名字只差拼写。FFM 侧不需要任何绑定：mps-ffm 只带 abi_* 探针和公式层的错误通道，没有伺服入口，所以先把探针库加载起来确认 abi_supports_ffm，再按符号名从世界库里取 servo_body_*，用 Linker 直接下行调用。
sv-s5-p3 = JNI 侧有一个 id 陷阱：servoBodyCreate 用句柄的失败契约回报 id，而那个契约把 0 当成失败，于是世界里的第一个伺服刚体在 Java 侧拿到 -1，之后每个调用都会被当成未知 id。C 入口返回 0，那是合法 id。上面那段 JNI 代码先用一个扔在场景外的替身占掉 id 0，就是为了绕开这一条。
sv-s5-p4 = 跑起来以后，用 servo_body_get_translation 看云台是否跟住了新目标；线速度只有 get 一个入口，角速度要走刚体句柄。要更软的云台就降 kp，要更硬的云台就升 kp；轮子到位的快慢由 kd 决定。所有数字都在创建时定下，改增益等于重建。
sr-tag = 实战教程 · 软体与刚体
sr-title = 软体压刚体：软球、刚体堆与悬垂布
sr-desc = 一个软球落在刚体盒堆上，一张软布盖在固定球上：代理碰撞体如何把软体接到刚体接触上，质量比决定谁被推动，接触刚度到底由哪个参数负责，以及迭代次数改变的是什么。
sr-intro = 软体与刚体之间没有一条专门的软-刚方程。开启碰撞后，每个自由粒子得到一个动态小球代理，世界的窄相与接触求解把这对球-盒、球-球接触当成普通刚体接触处理；软体一侧再把代理的结果读回粒子。本章先拆开这座桥，再用两个场景回答三个常见问题：软体推得动刚体堆吗，刚体会陷进布里吗，迭代次数改变什么。
sr-s1-title = 1 · 每个自由粒子一个代理球
sr-s1-p1 = soft_body_enable_collision 为每个自由粒子建立一个动态刚体和一个 Ball collider，半径就是 particle_radius；被钉住的粒子没有代理。物体上的 collide 标志置位后，积分层由这些代理驱动粒子，而不是把软体当成一个整体去和刚体求交。于是接触发生在球与盒、球与球之间，接触冲量也按普通刚体接触分配。
sr-s1-p2 = 半径必须是有限且大于零的值。再次启用会先拆掉旧的整套代理再按当前粒子重建，所以加完粒子或改过拓扑之后要再调一次；停用则移除代理并清掉 collide。同一个软体的代理之间通过碰撞组互相排除，否则间距小于两倍半径的相邻粒子会把自己炸开；其他软体和组 0 的刚体 collider 仍然会撞上。
sr-s1-p3 = 代理的质量就是粒子质量，即 1 除以 inv_mass。代理球的 collider 密度被设成 0，所以球的体积不会给它加质量；这条细节让两边动量交换对称，也是后面质量比讨论的全部来源。代理数量等于自由粒子数：七粒子的软球是七个代理，一张 64 粒子的布若有 4 个钉住，就是 60 个动态刚体。
sr-s2-title = 2 · 软球落在刚体堆上
sr-s2-p1 = 场景是三个 0.5 千克的动态盒子叠在固定地面上，一个七粒子的八面体软球从上方落下，每个粒子 0.02 千克，整球 0.14 千克。每个代理与盒子的接触质量比是 0.02 比 0.5，也就是 1 比 25；盒子获得的加速度是接触冲量除以 0.5 千克，而不是除以软球总质量。
sr-s2-p2 = 所以软体推得动堆吗？推得动，但只能用它代理携带的动量去推。轻粒子会顶起或推歪轻盒子，面对重得多的堆通常只是被挡住或从缝里滑开；把粒子质量调大、粒子数调多，或者让球带着更大速度落下，才会明显推动堆。没有额外的软体推力参数可以在接触之外加力。
sr-s2-p3 = 读回接触用 soft_body_read_contact_force：它把每个代理上所有活动接触对的 total_impulse 求和，按粒子顺序写三个分量，并返回粒子总数。collide 为假或没有代理时全为零。这个量是这一步交换的冲量，不是标定过的牛顿读数，所以拿它比较哪颗粒子吃力可以，拿它当测力计不行。
sr-s3-title = 3 · 软布盖在固定球上
sr-s3-p1 = 固定球用无父 collider 插入，建成之后不随任何刚体移动。布是 8 乘 8 的粒子网格，相邻粒子用 XPBD 距离约束相连，四个角钉在球上方，让它垂下来而不是整张滑走。粒子全部加完后再开 soft_body_enable_collision，半径 0.05 米；如果先开碰撞再加粒子，新粒子没有代理，会直接穿过球。
sr-s3-p2 = 刚体会陷进布里吗？先分清两件事。接触把代理球的中心挡在刚体表面一个半径之外；球在布下面时，粒子中心因此停在球顶上方一个半径处，所以画在粒子中心上的布会比球面高出一个半径，看起来像球陷进了布，其实是代理半径的偏移，不是求解器让球穿进去。盒子放在布上面时方向相反：盒底比布的中心面高出一个半径，盒子看起来浮在布上。半径调小偏移就小，但太小会让盒角从两个代理之间穿过去；粒子间距大于盒子的接触特征时也会漏。
sr-s3-p3 = 这张布没有登记三角形，所以它的刚体接触只走代理球这条路，距离约束只负责布自己的形状。渲染时按规则网格把四边形连起来即可；要登记面，就调 soft_body_add_triangle，它会把三条边也加成距离约束。无论哪种，代理半径和粒子质量仍是软-刚接触的旋钮。
sr-s4-title = 4 · 质量比、接触刚度与迭代次数
sr-s4-p1 = 质量比是软-刚交互里最有效的一根杠杆。代理质量等于粒子质量，所以软体总质量是粒子质量之和；接触只按代理质量分配冲量。一个 0.02 千克的代理撞 0.5 千克的盒子是 1 比 25，盒子动得很小；反过来盒子压布时，每个代理也只按自己的质量被推开。没有“软体总质量”参与单次接触。
sr-s4-p2 = 接触刚度呢？soft_body_enable_collision 没有 stiffness 参数。软体 API 里叫 stiffness 的参数属于软-软接触：self collision 与 cross collision 的 XPBD 排斥 compliance，0 表示硬；cohesion 的 stiffness 也是 compliance。软-刚接触是代理球与 rigid collider 之间的普通接触，没有一根“接触刚度”可以调。能调的是代理半径、粒子质量、刚体 collider 的摩擦与弹性，以及世界求解器的迭代次数。
sr-s4-p3 = 迭代次数有两套，互不相干。soft_body_configure_solver 的 iterations 是软体自身 XPBD 的高斯-赛德尔轮数，只收敛距离约束和体积约束；world_set_integration_parameters 的 solver_iterations 是刚体接触求解的轮数，范围 1 到 255，它决定盒堆和布上的接触压得多紧。soft_body_set_substeps 是在软体求解后追加的投影轮数，最多 4 轮，不是把 dt 切细。
sr-s4-th1 = 旋钮
sr-s4-th2 = 改变什么
sr-s4-th3 = 不改变什么
sr-s4-r1c1 = 粒子质量，也就是代理质量
sr-s4-r1c2 = 单次接触里软体一侧的惯性，以及它能推动或抵抗多少
sr-s4-r1c3 = 接触刚度；它不是材料刚度
sr-s4-r2c1 = particle_radius
sr-s4-r2c2 = 代理球与刚体表面之间的间隙，以及画在粒子中心时的视觉偏移
sr-s4-r2c3 = 质量比或软体自身边的柔软度
sr-s4-r3c1 = 世界求解器迭代次数
sr-s4-r3c2 = 代理与盒、球之间的接触收敛，盒堆压得更紧或更松
sr-s4-r3c3 = 软体距离约束的刚度，也不改变 dt
sr-s4-r4c1 = 软体 XPBD 迭代次数
sr-s4-r4c2 = 布与球自身边、体积约束的收敛
sr-s4-r4c3 = 刚体接触的穿透量或质量比
sr-s4-r5c1 = substeps
sr-s4-r5c2 = 软体求解后的额外投影轮数，最多 4 轮
sr-s4-r5c3 = 时间步长；帧仍只积分一次
sr-s5-title = 5 · 完整场景，四种宿主
sr-s5-p1 = 下面的程序把两个场景放进同一个世界：固定地面、三个盒子、八面体软球、固定球，以及四角钉住的布。它跑 300 步，然后打印顶盒高度、球的接触冲量和布的最低粒子。三个版本调用同一套 C 符号，区别只在宿主语言怎么声明和加载它们。
sr-s5-p2 = C 版本直接包含生成的头文件；JNI 版本通过 org.polaris2023.mps.MPSNative 调用已发布的方法；FFM 版本用 Linker 和 SymbolLookup 解析同名符号，先用 abi_supports_ffm 确认这个库确实支持 FFM，再用 MemorySegment 传结构体和数组。三个表面都存在，所以一个都没有省略。
sr-s5-p3 = 要改这个场景，先动量比：粒子质量和粒子数决定软体一侧的惯性，盒子质量决定另一侧。再动半径：它同时是接触间隙和视觉厚度。最后才动迭代次数：世界求解器管接触收敛，软体 XPBD 管布和球自己的边。
ti-tag = 实战教程 · 轮胎
ti-title = 轮胎模型：摩擦圆、滑移率与滑移角
ti-desc = 在射线投射载具上叠加一层 Pacejka 风格轮胎：为四个车轮配置参数，跑一个转向弯道与一次全力制动，读回每个车轮的纵向力与侧向力。
ti-s1-title = 1. 它是什么
ti-s1-p1 = 轮胎模型是五个 C 入口 —— tire_model_create、tire_model_set_params、tire_model_update、tire_model_get_forces、tire_model_remove —— 以及一一对应的五个 JNI 名称 tireModelCreate、tireModelSetParams、tireModelUpdate、tireModelGetForces、tireModelRemove。它不是第六种刚体：它挂在一个载具控制器 id 上，读取该控制器的车轮状态，底盘仍然由 vehicle_controller_create 创建。
ti-s1-p2 = tire_model_create(world, vehicle_id, wheel_count) 接受 1 到 32 个车轮，返回稳定 id，失败时返回 u32::MAX；JNI 包装不会把这个哨兵映射成 -1，具体见第 6 节。每个车轮以零角速度、零滑移、零载荷与零力初始化。tire_model_update 填充每个车轮的力槽，tire_model_get_forces 把某一个车轮的 fx 与 fy 复制到调用方提供的两个 double 里。单位是牛顿，不是冲量。
ti-s1-p3 = 每个车轮的默认参数是 peak_mu_long 1.2、peak_mu_lat 1.2、peak_slip_ratio 0.15、peak_slip_angle 0.15 rad、load_sensitivity 0.8、ellipse_factor 1.3。tire_model_set_params 每次替换某一个车轮的全部六个参数，不做合并；tire_model_remove 显式删除，且可重复调用。
ti-s2-title = 2. 六个参数与三条曲线
ti-s2-p1 = 六个参数都必须有限且严格为正；任何一个为零、为负、为 NaN 或无穷都会被 ERR_INVALID_ARGUMENT 拒绝，该车轮保留原来的六个值。wheel_index 必须小于创建时传入的车轮数。滑移率与椭圆因子无量纲；两个峰值滑移分别是比值与弧度；两个 mu 是摩擦系数，不是力。
ti-s2-p2 = 载荷敏感性让抓地力增长得比载荷慢：力的尺度是 mu * Fz * (Fz / 4000)^(n - 1)，其中 Fz 是法向载荷（牛顿），4000 N 是参考轮载。n = 1 时因子恒为 1；默认 0.8 时，6000 N 的车轮拿到 (6000/4000)^-0.2 ≈ 0.922 的参考系数，乘出来仍然是牛顿。
ti-s2-p3 = 两个力轴使用同一条曲线形状（侧向取负）。滑移低于峰值时是线性的 slip / peak；超过峰值后向峰值的 80% 饱和：sign(slip) * (0.8 + 0.2 * peak / |slip|)。两支在峰值处都等于 1，所以没有台阶。抱死车轮的 slip_ratio 为 -1；当峰值为 0.15 时得到峰值的 0.83，而不是零 —— 这正是抱死后仍然有制动力。
ti-s2-p4 = 组合滑移的截断就是摩擦圆：combined = hypot(fx, fy)，cap = peak_mu_long * Fz * 载荷因子 * ellipse_factor。合成向量超过 cap 时两个分量同乘 cap / combined，方向保持不变。注意 cap 只用纵向峰值构造：即使 peak_mu_lat 更大，当 ellipse_factor = 1 时纯侧向力仍会被纵向上限截断。
ti-s3-title = 3. 弯道与制动：一套测试装置
ti-s3-p1 = 下面的程序在 y = 0 建一块固定地面，在 y = 1 m 建底盘和四个车轮，前进方向为 -X（up x axle），并建立四轮轮胎模型，参数为 1.4/1.3/0.12/0.15/0.85/1.2。它先稳定 90 帧，再跑两个测试。每帧遵循头文件里的顺序：world_step，然后 vehicle_controller_update，最后 tire_model_update。
ti-s3-p2 = 弯道阶段把两个前轮转向 0.12 rad，给两个后轮各 1200 N 驱动力，跑 180 帧。车轮 0 是转向的前轮，所以侧向力 fy 承担过弯，纵向 fx 接近零（它不被驱动）；车轮 2 是驱动轮，fx 为正。符号跟轴一致：fx 沿前进方向，fy 沿车轴方向。
ti-s3-p3 = 制动阶段清除驱动力与转向，对四个车轮施加 1e9 的制动，并在车还在滚动时读一次车轮 2，停稳后再读一次。滚动时车轮已抱死而底盘未停，slip_ratio 约为 -1，fx 为负；停稳后分母被钳在 1 m/s，两个速度都为零，滑移为零，力回到零。
ti-s3-p4 = C 片段是完整程序；JNI 片段用 MPSNative 重复同一套搭建。FFM 片段从 T·6 已建好的 world 与载具开始，加载同一个 cdylib，先调用 abi_supports_ffm，把 struct Bool 镜像成单字节 group layout，并把每帧步进留给宿主已有的 world_step 与 vehicle_controller_update 绑定。
ti-s4-title = 4. 读回力
ti-s4-p1 = fx 沿滚动方向 fwd = up x axle 报告，其中 up 在有接触时是接触法线，在空中是 -suspension。fy 沿车轴，并且模型对侧向曲线取负，所以力与接触点的侧向速度相反。转向在轮胎更新之前已经旋转了车轴，因此轮胎更新必须跟在载具更新之后。
ti-s4-p2 = 滑移率是 (omega * r - v_fwd) / max(|v_fwd|, 1)，滑移角是 atan(v_lat / max(|v_fwd|, 1))。1 m/s 的下限让两者在静止时保持有限，也意味着慢速行驶的车可能报出很大的滑移率；这是归一化保护，不是物理速度。滑移是状态：轮速逐帧积分，所以设置驱动力后只调用一次更新几乎看不到最终的力。
ti-s4-p3 = 车轮按底盘质量的 6% 取质量，转动惯量为 0.5 * m * r^2。驱动力矩 engine_force * r 让它加速，上一帧的纵向力乘 r 让它减速，制动每帧减去 brake * r / inertia * dt，并钳制在零而不是反转。最后的 dt 让制动强度不再依赖宿主的调用频率。
ti-s4-p4 = 法向载荷在有接触且悬挂力为正时取悬挂力，否则退化为 chassis_mass * |gravity| / wheel_count。这个回退让悬在空中的车也能报力，但那些数字描述的是静态分摊，不是真实地面抓地。力是牛顿：如果你持有目标刚体的句柄，可以每步用 rigid_body_add_force_at_point 把力加在接触点上；第 5 节说明为什么载具底盘拿不到这个句柄。
ti-s5-title = 5. 与射线投射控制器的比较
ti-s5-p1 = 射线投射控制器与轮胎模型共享车轮状态，但分工不同。vehicle_controller_update 投射射线、计算悬挂载荷，并把悬挂、驱动力、制动力和摩擦冲量施加到底盘，由下一次 world_step 积分；friction_slip 与 side_friction_stiffness 调整这套内建摩擦。轮胎模型只读取同样的车轮变换与载荷，为每个车轮写两个数。
ti-s5-p2 = 两者有意保持独立。轮胎模块的文档明确说，报出的力不依赖 friction_slip：降低它只会改变控制器如何带动车，不改变 tire_model_get_forces 的返回值。反过来，改轮胎参数只改变报出的力，控制器施加的运动不变。于是同一辆车可以在不建第二个底盘的情况下比较控制器行为与 Pacejka 估计。
ti-s5-p3 = 头文件说要把计算出的力通过刚体冲量 FFI 施加到底盘。接口没有 vehicle_controller_get_body 这样的直接 getter：底盘由 vehicle_controller_create 在内部创建，tire_model_create 只接受载具 id。要施加力，宿主得自己解决句柄（例如用 world_body_snapshot 枚举刚体，再按位置或创建顺序找出底盘），这既脆弱又不在轮胎模型的契约里。更稳妥的做法是把这五个入口当力的观察器，让射线投射控制器继续负责运动。不要用载具 id 强转成刚体句柄。
ti-s5-p4 = 需要车真的动起来时用控制器；需要读抓地、标定两个 mu、或比较射线摩擦与基于滑移的曲线时用轮胎模型。两者不一致时，求解器积分出来的运动属于控制器，轮胎数字只是按实测滑移算出的假设力。头文件还固定了顺序：world_step 之后 vehicle_controller_update，之后 tire_model_update；接触法线、悬挂力与车轴只有在这个顺序下才是新鲜的。
ti-s6-title = 6. 失败模式与现场笔记
ti-s6-ul1 = create 失败码：world 为空 → ERR_NULL_POINTER (1)；wheel_count 为 0 或大于 32 → ERR_CAPACITY (4)；vehicle_id 不存在 → ERR_NOT_FOUND (3)。C 返回 u32::MAX。JNI 侧更麻烦：轮胎 id 是稠密 id，但 tireModelCreate 用了面向指针的 handle_or_fail，所以第一个模型 id 0 返回 -1，而真正的失败返回 4294967295（u32::MAX 未被映射），不是 -1。创建后应读 abiLastErrorCode，或按 4294967295 比较；vehicleControllerCreate 有同样的映射。
ti-s6-ul2 = set_params 失败码：六个参数中任何一个非有限或不大于零、wheel_index 越界 → ERR_INVALID_ARGUMENT (2)；id 不存在 → ERR_NOT_FOUND (3)。零摩擦被明确拒绝，所以不能靠 mu = 0 关掉某一轴。
ti-s6-ul3 = update 失败码：dt 非有限或不大于零 → ERR_INVALID_ARGUMENT；模型、载具控制器或底盘已不存在 → ERR_NOT_FOUND。模型里 wheel_index 超出控制器实际车轮数时该轮被跳过，保留上一帧的力，所以 wheel_count 要与真实车轮数一致。
ti-s6-ul4 = get_forces 失败码：输出指针为空 → ERR_NULL_POINTER (1)；wheel_index 越界 → ERR_INVALID_ARGUMENT (2)。返回 false 时 out 槽保持原值；应根据布尔值分支并读 abiLastErrorCode，而不是继续使用旧值。
ti-s6-ul5 = remove 对不存在的 id 也返回 true。删除载具控制器不会顺带删除轮胎模型：之后调用 update 会因 vehicle controller not found 而失败。先把轮胎模型 remove 掉，再销毁载具，最后 world_destroy。
ti-s6-ul6 = 空中回退使用静态分摊，因此无地面的测试台也会报出非零抓地力；这是测试装置的便利，不是物理结论。只有在车轮真正接触、悬挂力为正时，载荷敏感性才反映真实载荷转移。
ti-s6-ul7 = 制动的 dt 因子曾经缺失，同一个 brake 值在 120 Hz 下让车轮减速的速度是 30 Hz 的四倍；现在制动按 dt 缩放，效果与宿主调用频率无关。若你的参数是按旧行为标定的，需要重新标定。
tj-tag = / 教程
tj-title = 轨迹估算：一条弹道弧、一条滑翔弧与一个刚体
tj-desc = 从一个发射状态估算受力、积分一步，再把同一份环境交给真实刚体；四个直角坐标入口和两个滑翔入口都走同一套纯公式，最后引擎收到的正是估算器报告的那个力。
tj-s1-title = 六个入口
tj-s1-p1 = 四个直角坐标入口共用同一套纯公式：trajectory_estimate_forces 只读状态与环境，trajectory_integrate_step 基于同一份报告再走一步，trajectory_apply_forces_to_body 把同一份力加到世界里的刚体；trajectory_glide_estimate 与 trajectory_glide_integrate_step 则把状态换成滑翔的四个标量。第六个入口 trajectory_apply_forces_to_body_flag 与 apply 同参，只把返回类型换成 uint8_t。
tj-s1-t1-h1 = 入口
tj-s1-t1-h2 = 输入 → 输出
tj-s1-t1-h3 = Java 侧
tj-s1-t1-r1c1 = trajectory_estimate_forces
tj-s1-t1-r1c2 = TrajectoryState + TrajectoryEnvironment → TrajectoryForceReport
tj-s1-t1-r1c3 = 无
tj-s1-t1-r2c1 = trajectory_integrate_step
tj-s1-t1-r2c2 = 同一组结构 + dt → 下一状态 + 报告
tj-s1-t1-r2c3 = 无
tj-s1-t1-r3c1 = trajectory_apply_forces_to_body
tj-s1-t1-r3c2 = WorldHandle + 刚体句柄 + 环境 + wake_up → 报告
tj-s1-t1-r3c3 = trajectoryApplyForcesToBody
tj-s1-t1-r4c1 = trajectory_apply_forces_to_body_flag
tj-s1-t1-r4c2 = 同上 → uint8_t
tj-s1-t1-r4c3 = 无
tj-s1-t1-r5c1 = trajectory_glide_estimate
tj-s1-t1-r5c2 = TrajectoryGlideState + TrajectoryGlideEnvironment → TrajectoryGlideReport
tj-s1-t1-r5c3 = 无
tj-s1-t1-r6c1 = trajectory_glide_integrate_step
tj-s1-t1-r6c2 = 同上 + dt → 下一状态 + 报告（RK4）
tj-s1-t1-r6c3 = 无
tj-s1-p2 = 只有 apply 有 JNI 孪生：Java 从 trajectoryApplyForcesToBody 的 out_report 里读到估算器的五组向量，而四个纯公式入口没有 Java 包装。两个 apply 入口在拒绝时都不写报告，并把错误槽设为 ERR_INVALID_ARGUMENT 或 ERR_NOT_FOUND。
tj-s2-title = 发射点的受力
tj-s2-p1 = 发射状态取 (0,0,0) 与 (30,40,0) m/s：速度长度正好 50.00 m/s，所以阻力方向是 (-0.6,-0.8,0)。环境给出 2.0 kg、0.05 m^2、Cd 0.47、Cl 0.30、+z 的升力方向，以及重力 (0,-9.81,0)。
tj-s2-t1-h1 = 量
tj-s2-t1-h2 = 值
tj-s2-t1-h3 = 算术
tj-s2-t1-r1c1 = 相对速度
tj-s2-t1-r1c2 = 50.00 m/s
tj-s2-t1-r1c3 = sqrt(30^2 + 40^2)
tj-s2-t1-r2c1 = 动压
tj-s2-t1-r2c2 = 1 531.25 Pa
tj-s2-t1-r2c3 = 0.5 * 1.225 * 50^2
tj-s2-t1-r3c1 = gravity_force
tj-s2-t1-r3c2 = (0.00, -19.62, 0.00) N
tj-s2-t1-r3c3 = 2.0 * (0, -9.81, 0)
tj-s2-t1-r4c1 = drag_force
tj-s2-t1-r4c2 = (-21.59, -28.79, 0.00) N
tj-s2-t1-r4c3 = 1 531.25 * 0.05 * 0.47 * (-0.6, -0.8, 0)
tj-s2-t1-r5c1 = lift_force
tj-s2-t1-r5c2 = (0.00, 0.00, 22.97) N
tj-s2-t1-r5c3 = 1 531.25 * 0.05 * 0.30 * (0, 0, 1)
tj-s2-t1-r6c1 = total_force
tj-s2-t1-r6c2 = (-21.59, -48.41, 22.97) N
tj-s2-t1-r6c3 = 上边三个分量相加
tj-s2-t1-r7c1 = acceleration
tj-s2-t1-r7c2 = (-10.80, -24.20, 11.48) m/s^2
tj-s2-t1-r7c3 = total_force / 2.0
tj-s2-p2 = 阻力沿相对流动方向，升力沿 lift_direction，二者都正比于 q * A。reference_area 为 0、density 为 0 或相对速度平方不超过 1e-18 时，二者都写成零向量；升力系数为 0 时升力同样为零。
tj-s2-p3 = 写报告之前，估算器先校验五个 Vec3 是否有限、mass 是否为正、reference_area、density、Cd、Cl 是否非负。任何一条不成立就返回 Bool_FALSE、把错误槽写成 ERR_INVALID_ARGUMENT，并保持 out_report 原样。
tj-s3-title = 一步积分与解析抛物线
tj-s3-p1 = trajectory_integrate_step 是半隐式欧拉：先用报告里的 acceleration 更新速度，再用新速度更新位置，所以 dt 必须落在 (0,10] s。真空孪生把 reference_area 设为 0，只留重力，于是每一步都有闭式答案。
tj-s3-t1-h1 = 量
tj-s3-t1-h2 = 值
tj-s3-t1-h3 = 算术
tj-s3-t1-r1c1 = 真空一步后的速度
tj-s3-t1-r1c2 = (30.00, 35.10, 0.00) m/s
tj-s3-t1-r1c3 = (30, 40, 0) + (0, -9.81, 0) * 0.5
tj-s3-t1-r2c1 = 真空一步后的位置
tj-s3-t1-r2c2 = (15.00, 17.55, 0.00) m
tj-s3-t1-r2c3 = (0, 0, 0) + (30.00, 35.10, 0.00) * 0.5
tj-s3-t1-r3c1 = 顶点高度
tj-s3-t1-r3c2 = 81.55 m
tj-s3-t1-r3c3 = 40^2 / (2 * 9.81)
tj-s3-t1-r4c1 = 射程
tj-s3-t1-r4c2 = 244.65 m
tj-s3-t1-r4c3 = 2 * 30 * 40 / 9.81
tj-s3-t1-r5c1 = 有阻力一步后的状态
tj-s3-t1-r5c2 = v (24.60, 27.90, 5.74) m/s；p (12.30, 13.95, 2.87) m
tj-s3-t1-r5c3 = v + a * 0.5，再用新速度乘 0.5
tj-s3-p2 = 真空那两行是解析解：顶点 t = 40 / 9.81 = 4.077 s，射程对应 8.155 s 的飞行。有阻力时同样的 0.5 s 把速度从 50.00 压到 37.64 m/s，位置只到 (12.30, 13.95, 2.87) m；阻力和升力都用发射点的 q，因为一步之内状态没有再更新一次。
tj-s3-p3 = 积分返回的报告是输入状态上的力，不是这一步的平均值；apply 也用同一份报告，所以二者在同一个状态上必然相等。reference_area = 0 只关掉气动力，重力仍在，它不是把重力设为零的开关。
tj-s4-title = 滑翔：指数大气里的升力与阻力
tj-s4-p1 = 滑翔模型把状态压成四个标量：速度、航迹角、高度、航程。环境给出行星重力与半径、弹道系数 beta（等于 m / (Cd * A)，这里取 366.2 kg/m^2）、升阻比 L/D、倾侧角，以及指数大气的参考密度和标高：rho = reference_density * exp(-max(h,0) / scale_height)，q = 0.5 * rho * v^2。
tj-s4-t1-h1 = 量
tj-s4-t1-h2 = 值
tj-s4-t1-h3 = 算术
tj-s4-t1-r1c1 = 密度
tj-s4-t1-r1c2 = 0.37775 kg/m^3
tj-s4-t1-r1c3 = 1.225 * exp(-10 000 / 8 500)
tj-s4-t1-r2c1 = 动压
tj-s4-t1-r2c2 = 7 555 Pa
tj-s4-t1-r2c3 = 0.5 * 0.37775 * 200^2
tj-s4-t1-r3c1 = 阻力加速度
tj-s4-t1-r3c2 = 20.63 m/s^2
tj-s4-t1-r3c3 = 7 555 / 366.2
tj-s4-t1-r4c1 = 升力加速度
tj-s4-t1-r4c2 = 10.32 m/s^2
tj-s4-t1-r4c3 = 20.63 * 0.5
tj-s4-t1-r5c1 = 当地重力
tj-s4-t1-r5c2 = 9.776 m/s^2
tj-s4-t1-r5c3 = 9.80665 * (6 378 136.3 / 6 388 136.3)^2
tj-s4-t1-r6c1 = speed_dot
tj-s4-t1-r6c2 = -19.78 m/s^2
tj-s4-t1-r6c3 = -20.63 - 9.776 * sin(-5 deg)
tj-s4-t1-r7c1 = flight_path_angle_dot
tj-s4-t1-r7c2 = +0.00291 rad/s
tj-s4-t1-r7c3 = 10.32 / 200 + (200 / 6 388 136.3 - 9.776 / 200) * cos(-5 deg)
tj-s4-t1-r8c1 = altitude_dot
tj-s4-t1-r8c2 = -17.43 m/s
tj-s4-t1-r8c3 = 200 * sin(-5 deg)
tj-s4-t1-r9c1 = downrange_dot
tj-s4-t1-r9c2 = 198.93 m/s
tj-s4-t1-r9c3 = 6 378 136.3 * 200 * cos(-5 deg) / 6 388 136.3
tj-s4-p2 = gamma_dot 的两项在这里几乎抵消：升力项 0.0516 rad/s，曲率与重力项 -0.0487 rad/s，净 +0.0029 rad/s，所以航迹角在 1 s 里只抬高 0.17 度。把 L/D 调到 0 就只剩负项，滑翔体低头。
tj-s4-p3 = trajectory_glide_integrate_step 用四阶 Runge-Kutta：k1 到 k4 各求一次报告，状态按 dt/6 的加权和前进；返回的报告是 k1，也就是输入状态上的导数。速度前进后被夹到非负，dt 同样限制在 (0,10] s。滑翔没有 apply 孪生：它既不读刚体，也写不到刚体上。
tj-s5-title = 同一状态，放到刚体上
tj-s5-p1 = trajectory_apply_forces_to_body 先读刚体的 translation 与 linvel 组成 TrajectoryState，再调用与估算器完全相同的那个力函数，最后 body.add_force(total_force, wake_up)。所以只要刚体状态等于估算状态，报告就逐位相同：不是接近，是同一个函数、同一组输入。
tj-s5-p2 = 质量要对上：报告的 acceleration 除以 env.mass，而引擎用刚体自己的质量去除同一个力。程序里两者都是 2.0 kg，刚体质量由 rigid_body_builder_set_additional_mass 给出，rigid_body_get_mass 读回 2.000。若两个质量不同，力仍然相同，加速度不再相同。
tj-s5-p3 = 重力只能有一个来源。世界用 world_create((0,0,0)) 建，环境里的 gravity 才是唯一的重力；如果世界本身已经有重力，再把同一个 gravity 放进环境，刚体每个轴都会被加速两次。
tj-s5-p4 = 力在默认配置下活一步：world_step 结束时会清掉用户力，所以每帧要在步进之前重新 apply 一次，而不是 apply 一次让它一直加速。需要自己管理生命周期时，两个入口都带同一个 wake_up 参数；flag 变体只是把返回类型换成 uint8_t。
tj-s5-p5 = 刚体从 builder 插入后，附加热质量要等第一次 world_step 才折进质量属性，所以程序先走 1 ms，再把位姿和速度重新设回发射状态。之后一次 0.5 s 的 world_step 给出 v = (24.602, 27.898, 5.742) m/s、p = (12.301, 13.949, 2.871) m，与 trajectory_integrate_step 的同一步只差浮点舍入。
tj-s6-title = 完整程序与四种宿主
tj-s6-p1 = C 程序是一个翻译单元，只包含 rigid_body.h；四个直角坐标入口和两个滑翔入口都在同一个 cdylib 里，构建命令是 cc trajectory.c -lm 加库名。它从发射点算起，最后打印三行对照：报告相等、刚体步与积分步一致、错误槽为 0。
tj-s6-p2 = JNI 侧只有一个孪生 trajectoryApplyForcesToBody：环境被拆成标量，外加一个 out_report 指针，没有 TrajectoryState 或 TrajectoryEnvironment 结构体。因此 Java 拿不到 estimate、integrate 与两个 glide 的独立入口，但能从 apply 的报告里读到同样的五组向量：gravity、drag、lift、total、acceleration。
tj-s6-p3 = FFM 不另设表面：同一个 cdylib 导出的任何 C 符号都能用 Linker、SymbolLookup 与 MemorySegment 直接调。程序先通过 abi_supports_ffm 探测，它来自 mps-ffm 兼容层，不在这份生成头文件里，所以按名字查找；随后把 TrajectoryEnvironment 按 14 个 f64、报告按 15 个 f64 铺开。struct Bool 只有一个字节，downcall 里按 JAVA_BYTE 传递。
tj-s6-p4 = C 程序最后三行是 report equal: yes、agreement: yes 与 errors 0；JNI 与 FFM 打印的是同一个 total fy，因为三者拿到的是同一份报告。把 env.mass 改成别的值，报告仍相等而加速度对不上；给世界再加一份重力，报告仍相等而轨迹偏离。这两条是这套入口最容易踩的坑。
nav-tutorial-force-field = 外力场
nav-tutorial-servo = 伺服驱动
nav-tutorial-trajectory = 弹道与滑翔
nav-tutorial-tire = 轮胎模型
nav-tutorial-hair = 头发
nav-tutorial-rope-knot = 绳索打结
nav-tutorial-balloon = 热气球
nav-tutorial-soft-rigid = 软刚耦合

bm-tag = // 教程 · 双黑洞并合
bm-title = 双黑洞并合：chirp 质量、旋进时钟与引擎真正积分的那条轨道
bm-desc = 一个 cosmos 世界里的两个黑洞：辐射只认 chirp 质量，20 Hz 的波给出分离，频率导数与并合时标，410 Mpc 处的应变与旋进信噪比，以及 mps-cosmos 真正积分的牛顿质点轨道——每个数字都是本文重算的闭式。
bm-intro = 本章把一个事件拆成两半。公式层回答辐射问题：mps_formula::relativity 导出 chirp_mass、gw_frequency_derivative、gw_inspiral_time_to_coalescence、gw_strain_amplitude 与 gw_inspiral_snr，下面的 Rust 段把五个入口都调了一遍。cosmos 世界回答力学问题：两个注册为 n-body 源的刚体，按与其他天体完全相同的单极平方反比律互相吸引，由 Yoshida4 辛格式积分。两半在一个频率上会合，20 Hz：交给引擎的分离与两个速度来自 20 Hz 的开普勒轨道，公式层则给出这条轨道还剩多久。
bm-intro-note = cosmos.h 里没有任何引力波入口：在这个头文件里 grep chirp 与 gw_ 一无所获，所以引擎无法用辐射阻尼一条轨道。本文的每个辐射数字都来自 mps-formula（以 rigid_body.h 里的 relativity_* C 入口发布，没有 JNI 方法），每个力学数字都来自 cosmos.h。这个分工正是本文的要点，不是需要糊过去的缺口。
bm-s1-title = 1. 两个质量，一个 chirp 质量
bm-s1-p1 = 黑洞没有物态方程、没有通常意义上的半径、也没有潮汐响应：到领头阶，一个双星只需要两个质量。四极辐射依赖的那个组合是 chirp 质量，它也是频率演化里唯一出现的质量组合。36 与 29 个太阳质量给出 28.0956 个太阳质量；对称质量比 0.24710 记录了这一对并不相等，两个视界半径分别是 106.320 km 与 85.647 km。
bm-s1-p2 = 恒等式 M_c = M eta^(3/5) 说明了为什么 chirp 质量比任一分量的份额都小：eta = 0.24710 时因子是 0.4321，于是 65 个太阳质量的总质量辐射起来像 28.1。第三行是整段旋进赖以成立的时间标尺：G M_c / c^3 = 1.383886e-4 s，即 chirp 时间。
bm-s1-t1-h1 = 量
bm-s1-t1-h2 = 值
bm-s1-t1-h3 = 算术
bm-s1-t1-r1c1 = m1
bm-s1-t1-r1c2 = 7.158492e31 kg = 36 Msun
bm-s1-t1-r1c3 = 36 * M_SUN
bm-s1-t1-r2c1 = m2
bm-s1-t1-r2c2 = 5.766563e31 kg = 29 Msun
bm-s1-t1-r2c3 = 29 * M_SUN
bm-s1-t1-r3c1 = M
bm-s1-t1-r3c2 = 1.292505e32 kg = 65 Msun
bm-s1-t1-r3c3 = m1 + m2
bm-s1-t1-r4c1 = M_c
bm-s1-t1-r4c2 = 5.586717e31 kg = 28.0956 Msun
bm-s1-t1-r4c3 = (m1 m2)^(3/5) / (m1 + m2)^(1/5)
bm-s1-t1-r5c1 = eta
bm-s1-t1-r5c2 = 0.24710
bm-s1-t1-r5c3 = m1 m2 / M^2
bm-s1-t1-r6c1 = G M_c / c^3
bm-s1-t1-r6c2 = 1.383886e-4 s
bm-s1-t1-r6c3 = 6.67430e-11 * 5.586717e31 / 299792458^3
bm-s1-note = chirp_mass 只要求两个质量有限且为正，没有别的前提。轨道按圆轨道假定，偏心率不进入计算；20 Hz 上的真实旋进早已圆化，所以 t_c 与 df/dt 都只按 e = 0 写。
bm-s2-title = 2. 20 Hz 的波所对应的那条轨道
bm-s2-p1 = 引力波频率是轨道频率的两倍，而牛顿开普勒轨道在该频率上把分离钉死：f_gw = 2 f_orb = (1 / pi) sqrt(G M / a^3)。公式层里没有任何入口做这个换算——在 relativity 模块里 grep chirp 与 gw_，得到的正是那五个函数，没有第六个能做这件事——所以本文用一行 Rust 算它，再把结果喂给世界。
bm-s2-p2 = 20 Hz 时分离是 1297.656 km，等于两个视界半径之和的 6.7598 倍。轨道速度是 0.27197 c，所以牛顿描述是一张快照而不是真理：27% 的轨道速度意味着后牛顿修正有几个百分点，而最先失效的假设是质点假设，失效地点在视界。
bm-s2-t1-h1 = 量
bm-s2-t1-h2 = 值
bm-s2-t1-h3 = 算术
bm-s2-t1-r1c1 = 分离 a
bm-s2-t1-r1c2 = 1297.656 km
bm-s2-t1-r1c3 = (G M / (pi f)^2)^(1/3)，f = 20 Hz
bm-s2-t1-r2c1 = 视界半径之和
bm-s2-t1-r2c2 = 191.967 km
bm-s2-t1-r2c3 = 2 G m1 / c^2 + 2 G m2 / c^2 = 106.320 + 85.647 km
bm-s2-t1-r3c1 = a 与视界半径之和之比
bm-s2-t1-r3c2 = 6.7598
bm-s2-t1-r3c3 = 1297.656 / 191.967
bm-s2-t1-r4c1 = 相对速度
bm-s2-t1-r4c2 = 81534.109 km/s = 0.27197 c
bm-s2-t1-r4c3 = sqrt(G M / a)
bm-s2-t1-r5c1 = 质心分配与两个速度
bm-s2-t1-r5c2 = r1 578.954 km，r2 718.702 km；v1 36376.756 km/s，v2 45157.353 km/s
bm-s2-t1-r5c3 = a m2 / M，a m1 / M，速度按同样的比例分
bm-s2-note = 最后一个要紧的量是牛顿轨道的终点：总质量的施瓦西 ISCO 在 6 G M / c^2 = 575.901 km，是 20 Hz 分离的 0.4438，那里的引力波频率是 67.646797 Hz。从 20 Hz 到该频率，双星还剩 13.5 圈；引擎跑的四圈是其中的前 30%。
bm-s3-title = 3. 频率导数与并合时标
bm-s3-p1 = 四极辐射以 chirp 质量固定的速率带走能量，轨道则以啁啾回应：df/dt = (96/5) pi^(8/3) (G M_c / c^3)^(5/3) f^(11/3)。gw_frequency_derivative 返回的正是它，gw_inspiral_time_to_coalescence 返回它的积分，t_c = (5/256) c^5 / (G^(5/3) pi^(8/3) f^(8/3) M_c^(5/3))。
bm-s3-p2 = 同一对入口给出两个数。20 Hz 处的频率导数是每秒 8.8711 Hz，也就是探测器频带下沿会看到的速率；并合时标是 0.845441 s。同一个入口在 ISCO 频率处返回 0.032797 s，于是剩下的 0.845441 s 里有 0.812644 s 花在 20 Hz 到 67.6 Hz 之间，最后 33 ms 花在牛顿质点轨道已经不再是物理的区域里。
bm-s3-t1-h1 = 量
bm-s3-t1-h2 = 值
bm-s3-t1-h3 = 算术
bm-s3-t1-r1c1 = df/dt 的系数
bm-s3-t1-r1c2 = 1.504994e-4
bm-s3-t1-r1c3 = (96/5) pi^(8/3) (G M_c / c^3)^(5/3)
bm-s3-t1-r2c1 = 20 Hz 处的 df/dt
bm-s3-t1-r2c2 = 8.8711 Hz/s
bm-s3-t1-r2c3 = 1.504994e-4 * 20^(11/3)
bm-s3-t1-r3c1 = 20 Hz 处的 t_c
bm-s3-t1-r3c2 = 0.845441 s
bm-s3-t1-r3c3 = (5/256) c^5 / (G^(5/3) pi^(8/3) f^(8/3) M_c^(5/3))
bm-s3-t1-r4c1 = ISCO 频率处的 t_c
bm-s3-t1-r4c2 = 0.032797 s
bm-s3-t1-r4c3 = 同一表达式，f = 67.6468 Hz
bm-s3-t1-r5c1 = 从 20 Hz 起的引力波周数
bm-s3-t1-r5c2 = 27.0541 周 = 13.5271 圈
bm-s3-t1-r5c3 = (8/5) f t_c
bm-s3-note = 引力波周数是频率的积分，不是第二个公式：(8/5) f t_c = 27.0541 周，按引力波周期两倍换成轨道就是 13.5271 圈。这个积分收敛，是因为频率按剩余时间 t_c - t 的 -3/8 次幂上升，周数都堆在末尾；ISCO 之后的圈数没有闭式，五个入口也不假装有。
bm-s4-title = 4. 410 Mpc 处的应变与旋进信噪比
bm-s4-p1 = 应变振幅是探测器真正测量的量，它离 chirp 质量只差一次除法：h = (4/d) (G M_c / c^2)^(5/3) (pi f)^(2/3)。gw_strain_amplitude 实现的就是这个表达式，频率用它收到的那个参数。最后一个因子正是约定分岔处：探测器文献写 (pi f / c)^(2/3)，所以该入口在 20 Hz、410 Mpc 处给出的 2.484547e-16 是文献应变 5.546683e-22 的 c^(2/3) = 447933.766 倍。两个数都列出来，能与探测器对照的是第二个。
bm-s4-p2 = 信噪比入口是频带估计，不是匹配滤波：rho = h_rss sqrt(带宽 / S_n)，把平坦单边噪声功率谱当作一个标量。用它自己给的参考频带 20 到 400 Hz、每 Hz 1e-46，频带因子是 1.949359e24，代入文献应变得到 410 Mpc 处的 rho = 1081.25。距离翻倍则减半，820 Mpc 处 540.62，因为 h 是唯一依赖距离的因子。
bm-s4-t1-h1 = 量
bm-s4-t1-h2 = 值
bm-s4-t1-h3 = 算术
bm-s4-t1-r1c1 = 410 Mpc 处的 h（入口原样）
bm-s4-t1-r1c2 = 2.484547e-16
bm-s4-t1-r1c3 = (4/d) (G M_c / c^2)^(5/3) (pi f)^(2/3)
bm-s4-t1-r2c1 = c^(2/3)
bm-s4-t1-r2c2 = 447933.766
bm-s4-t1-r2c3 = 299792458^(2/3)
bm-s4-t1-r3c1 = 文献应变
bm-s4-t1-r3c2 = 5.546683e-22
bm-s4-t1-r3c3 = 2.484547e-16 / 447933.766
bm-s4-t1-r4c1 = 频带因子
bm-s4-t1-r4c2 = 1.949359e24
bm-s4-t1-r4c3 = sqrt((400 - 20) / 1e-46)
bm-s4-t1-r5c1 = rho
bm-s4-t1-r5c2 = 410 Mpc 处 1081.25，820 Mpc 处 540.62
bm-s4-t1-r5c3 = h sqrt(频带 / S_n)，而 h 按 1/d 下降
bm-s4-note = 两个核对让它站得住。镜像测试对同一频带断言 h_rss 取 1e-21 时结果是 1949，而 1e-21 乘上面的频带因子正是 1949.359，所以该入口对应变是线性的，上面的因子就是入口自己的因子。绝对值按入口文档只是量级估计——真实的搜索对成形功率谱积分，对这类事件报告约 24——所以本文只用 rho 说明距离与频带的标度，从不当成探测预报。
bm-s5-title = 5. 世界：两个互相拉扯的源
bm-s5-p1 = 力学那一半不需要任何新定律。cosmos_satellite_builder 造一个惯性张量按均匀球取的动态刚体，cosmos_world_insert_body_as_gravity_source 把它插入并把质量注册成 n-body 源，两个源之间的互相吸引就是其他刚体感受到的同一种单极力：a = G m d / |d|^3，加上世界的软化项，此处为零。世界模式 2 是 Yoshida4，四阶辛格式，所以设成轨道的状态会一直是轨道。
bm-s5-p2 = 初值取在质心系里：一号在正 578.954 km、速度正 36376.756 km/s，二号在负 718.702 km、速度负 45157.353 km/s，两者在同一条轴上，于是总动量严格为零，质心不动。一步是 1 ms，一圈是 100 步；循环跑 400 步，四圈。
bm-s5-p3 = 读回就是核对。每 100 步程序读两个平移和两个速度，打印分离、相对速度与质心的 x。分离必须回到 1297.656 km、相对速度必须回到 81534.109 km/s，因为力是中心力、格式是辛的；四阶格式一圈的相位误差按 (dt / P)^4 缩放，这里是 1e-8，正好落在最后一个打印位上，所以 400 步之后分离仍是 1297.656 km、相对速度仍是 81534.109 km/s，最后一位允许差一。质心必须停在 0 m 的舍入误差内，因为两个力等大反向。
bm-s5-note = 引擎不做什么同样要紧：它不辐射。既没有 2.5 阶后牛顿项，也没有任何 cosmos.h 入口能让轨道因引力波发射而收缩，所以四圈里分离一直是 1297.656 km，而公式层说真实的双星只剩下 0.845441 s。世界是那张快照，公式层是那只钟。
bm-s6-title = 6. 完整程序，四个宿主
bm-s6-p1 = 下面的完整程序就是第 5 节的设定加上它前面的算术：每个程序自己从常数算出分离、质心分配与两个速度，建好世界，再把读回打印四次。把代码组切到 JNI 或 FFM，可以看到同一个运行换另一套接口。
bm-s6-p2 = C 这一版只包含 cosmos.h。rigid_body.h 与 cosmos.h 各自 typedef 了 struct Bool，而只有 struct Vec3 带包含守卫，所以同一个翻译单元无法同时包含两者；于是发布在 rigid_body.h 里的五个引力波入口 relativity_chirp_mass、relativity_gw_frequency_derivative、relativity_gw_inspiral_time_to_coalescence、relativity_gw_strain_amplitude 与 relativity_gw_inspiral_snr，在本文的 C 程序里没有调用者——上面的 Rust 段才是它们的调用者。
bm-s6-p3 = 两个 Java 宿主的缺口不一样。mps-jni 发布了 cosmos_* 方法与错误槽，却没有任何一个引力波入口的方法，所以两个 Java 程序都把开普勒换算自己写一遍，从不调用 relativity 符号。JNI 版走 org.polaris2023.mps.MPSNative，把失败哨兵读成 -1；FFM 版用 SymbolLookup 解析同一批符号，并以 abi_supports_ffm 作为前置闸，每个 struct Vec3 都以指针穿过边界、落到 MemorySegment 上，从不按值传递。
bm-s6-p4 = 两个 Java 宿主加载的是同一个库，这也是两者行为上唯一的不同之处：JNI 宿主把 Java_* 符号与 C ABI 放在同一个文件里，FFM 宿主只需要 C ABI。两个 Java 程序都调不到那五个公式入口，本文的任何变体都不假装能调。
cq-tag = 实战教程 · 命令环
cq-title = 定步长主循环与命令环
cq-desc = 一个 240 Hz 的步进循环、一个 60 Hz 的写命令时钟，以及把两者接起来的 CommandType：命令写进共享竞技场的命令环，在每一步开头被排空。
cq-s1-title = 1. 两个时钟，一个环
cq-s1-p1 = 宿主循环通常跑两个频率：物理按固定步长前进，游戏逻辑按帧率写命令。这里取 240 Hz 步进（dt = 1/240 s）和 60 Hz 写命令，于是每个写命令帧正好对应四个物理步。两者之间没有函数调用，只有一块共享内存：竞技场的命令环。
cq-s1-p2 = 环由 world_create_shared_arena 随竞技场一起创建，参数是 max_bodies、max_colliders、max_events、max_commands；四个都必须大于零，否则调用被拒。创建之后用 world_shared_arena_descriptor 一次取回 [地址, 总字节数, epoch]，映射那块内存；竞技场跨多个映射时 flags 的 bit 0（MPS_CORE_ARENA_FLAG_SEGMENTED）会被置位，此时必须用 world_get_shared_arena_segment_* 分别映射，不能按一个缓冲区读。
cq-s1-p3 = 环的几何全在头上：偏移 96 是环基址（u64），偏移 56 是每个命令槽的字节数（协议 v3 是 64），偏移 44 是 cmd_write，既是写索引也是待处理条数。生产者只有宿主，消费者只有 world_step：写满一个 64 字节槽，再把 cmd_write 加一；引擎在步首读 [0, min(cmd_write, max_commands))，读完把 cmd_write 归零，所以环在一个步进之内不会回绕。
cq-s1-p4 = 两个时钟的接缝就在这里。60 Hz 写入的命令在下一次 240 Hz 步进的开头就被排空，延迟最多 1/240 s；命令在排空它的那一步就完成应用，不会被摊到整个 1/60 s 帧上。想让一个力覆盖整帧，就要在四个步上都写它，否则它只交付四分之一的冲量。
cq-s2-title = 2. 十个 CommandType
cq-s2-p1 = 本构建说命令协议 v3，CommandType 从 0 编到 15（CommandType_MAX = 15，即 ApplyImpulseAtPoint）。下表是覆盖力、力矩、速度、位姿、冲量、角冲量、睡眠状态、旋转和重力缩放的十个编号，也是写命令时最常用的一组；10 到 15 是同一张表里的其余六条（阻尼、点作用力/冲量、轴角、角速度），本页不展开。
cq-s2-th1 = 数值
cq-s2-th2 = 命令
cq-s2-th3 = 参数与作用
cq-s2-r1c1 = 0
cq-s2-r1c2 = AddForce
cq-s2-r1c3 = a0..a2 = 力，单位 N，作用在质心。
cq-s2-r2c1 = 1
cq-s2-r2c2 = AddTorque
cq-s2-r2c3 = a0..a2 = 力矩，单位 N·m。
cq-s2-r3c1 = 2
cq-s2-r3c2 = SetVelocity
cq-s2-r3c3 = a0..a2 = 线速度，单位 m/s；直接覆盖当前速度。
cq-s2-r4c1 = 3
cq-s2-r4c2 = SetPose
cq-s2-r4c3 = a0..a2 = 位置，a3..a6 = 单位四元数 (x, y, z, w)；全零四元数表示保持当前朝向。
cq-s2-r5c1 = 4
cq-s2-r5c2 = ApplyImpulse
cq-s2-r5c3 = a0..a2 = 冲量，单位 N·s，作用在质心。
cq-s2-r6c1 = 5
cq-s2-r6c2 = ApplyTorqueImpulse
cq-s2-r6c3 = a0..a2 = 角冲量，单位 N·m·s。
cq-s2-r7c1 = 6
cq-s2-r7c2 = WakeUp
cq-s2-r7c3 = 无参数：唤醒目标刚体。
cq-s2-r8c1 = 7
cq-s2-r8c2 = Sleep
cq-s2-r8c3 = 无参数：让目标刚体睡眠，也是唯一不唤醒它的命令。
cq-s2-r9c1 = 8
cq-s2-r9c2 = SetRotation
cq-s2-r9c3 = a0..a3 = 单位四元数 (x, y, z, w)。v2 的轴角含义已经移到 13 号，按旧格式写这里会被拒。
cq-s2-r10c1 = 9
cq-s2-r10c2 = SetGravityScale
cq-s2-r10c3 = a0 = 重力缩放，可以为负（反重力）。
cq-s2-p2 = 每个槽固定带七个 f64（a0..a6），但每条命令只消费其中几个：WakeUp 和 Sleep 不消费参数，重力缩放和阻尼各消费一个，向量类消费三个，SetRotation 消费四个，SetPose 消费七个。用不到的槽位内容不会被读取，也不会被校验。
cq-s2-p3 = 四元数必须是单位长度，容差是 |‖q‖ − 1| ≤ 1e-3；超出就整条拒绝，不会被归一化。SetPose 的全零四元数是唯一的例外，那是 v2 兼容的“保持当前朝向”哨兵。除了 Sleep，每条命令应用时都会唤醒刚体。
cq-s3-title = 3. 60 Hz 写，240 Hz 步
cq-s3-p1 = 宿主循环的形状很简单：每四步是一次写命令帧，其余三步只步进。真正的约定在写命令的那一段：只在两步之间写，写完一个槽再抬索引，绝不跨步写。
cq-s3-p2 = 骨架里的 ring_push 在最后一节完整给出；它做三件事：取 cmd_write 作为槽号，把类型、body_index 和前三个参数写进槽，再以 Release 抬索引。索引是整个槽的发布点，所以槽的字节必须先写完。body_index 不是句柄，而是刚体在迭代顺序里的位置，下一节说明它从哪里来。
cq-s3-p3 = 容量要按最坏一帧的命令数选。max_commands 在创建时定下，上限是 MPS_CORE_MAX_ARENA_COMMANDS（1e8）；cmd_write 超过它时，排空只读前 max_commands 条、把索引归零，多余命令被丢弃，并在错误槽里留下 ERR_CAPACITY。两个名字相近的上限是别的东西：MAX_FORCE_QUEUE_CAPACITY（1 << 20）是力队列的容量上限，MAX_INGRESS_SLOTS（1 << 16）是 ingress 通道的上限。
cq-s3-p4 = 还要记住它是单生产者环：只有一个线程写，步进期间不写，写入发生在两次 world_step 之间。这样的约束换来的是完全无锁：写命令不取世界门，也不会因为引擎在步进而阻塞。
cq-s4-title = 4. 一步的开头排空什么
cq-s4-p1 = world_step 先校验 dt：必须有限且在 (0, 1] 之内，否则整步直接返回，命令还留在环里等下一次有效步进。校验通过后才进入每一帧，顺序是固定的：先排空 ingress（add_force / add_torque 可选的锁自由通道），再排空竞技场命令环，然后才轮到力定律和积分。
cq-s4-li1 = 只有 cmd_write 非零才排空：环空时这一步不付任何代价。
cq-s4-li2 = 上限先钳住：只读 [0, min(cmd_write, max_commands))，写索引再大也绝不会读进事件环。
cq-s4-li3 = 先做握手检查：flags 的 16..32 位必须是 MPS_CMD_PROTOCOL_VERSION（3），否则整批拒绝，并按这一批的条数一次计入。
cq-s4-li4 = 逐条解码 cmd_type；本构建不认识的编号直接拒绝，不做任何近似。
cq-s4-li5 = 只校验这条命令消费的参数是否有限；未消费的槽位不读。
cq-s4-li6 = 用本步重建的索引映射解析 body_index。映射每次排空都重建，因为删掉再插入会改变位置；旧映射会把命令指到别的刚体或死句柄上。
cq-s4-li7 = 应用或拒绝：应用时唤醒刚体；第一条拒绝写进错误槽，所有拒绝都计入计数。
cq-s4-li8 = 读完把 cmd_write 归零，所以这一步之后环是空的，下一步从槽 0 重新开始。
cq-s4-p2 = 命令在力定律之前落地，所以同一步里命令写进刚体的速度或力会被本步的力定律和积分看见；一条命令要么完全应用，要么完全拒绝，不存在应用一半的状态。
cq-s5-title = 5. 拒绝是怎么计数的
cq-s5-p1 = 计数在头上的偏移 124（cmd_rejected），u32、从竞技场创建起累计、用 fetch_add 递增，成功的一步不会把它清零。读法有两条：直接读映射里的那个字（不取世界门），或调 world_get_shared_arena_rejected_commands（取门，JNI 名 worldArenaRejectedCommands）。同一个字，答案相同。
cq-s5-p2 = 一步之内可能有不止一条拒绝，但错误槽只放得下第一条：last_error_code / last_error_message（JNI 是 abiLastErrorCode）报第一条，计数器覆盖其余。所以检查顺序是先看计数有没有变，再看错误消息。
cq-s5-th1 = 触发条件
cq-s5-th2 = 结果
cq-s5-r1c1 = flags 的 16..32 位不是命令协议 3
cq-s5-r1c2 = ERR_UNSUPPORTED (5)：整批拒绝，按条数一次计入
cq-s5-r2c1 = cmd_type 超过 CommandType_MAX (15)
cq-s5-r2c2 = ERR_UNSUPPORTED (5)：这一条计入
cq-s5-r3c1 = 被消费的参数里有 NaN 或无穷
cq-s5-r3c2 = ERR_INVALID_ARGUMENT (2)：这一条计入
cq-s5-r4c1 = body_index 指向的刚体不存活
cq-s5-r4c2 = ERR_NOT_FOUND (3)：这一条计入
cq-s5-r5c1 = 四元数不是单位长度（容差 1e-3）
cq-s5-r5c2 = ERR_INVALID_ARGUMENT (2)：归一化不会替代拒绝
cq-s5-r6c1 = 阻尼为负
cq-s5-r6c2 = ERR_INVALID_ARGUMENT (2)：这一条计入
cq-s5-r7c1 = cmd_write 超过 max_commands
cq-s5-r7c2 = ERR_CAPACITY (4)：多余命令被丢弃，但不计入拒绝计数
cq-s5-p3 = 被拒绝的命令不会落到刚体上，所以不存在“看起来生效了、其实被改小”的情况。反过来，计数为零也不等于命令都按你的意思生效：SetPose 的全零四元数是合法的“保持朝向”，一条语法正确、语义写错的命令不会被任何人拦下。
cq-s6-title = 6. 完整场景：三条命令，三个速度
cq-s6-p1 = 场景取零重力，三个 1 kg 的刚体，没有碰撞体，所以每个速度都能手算出来。命令只用三种：SetVelocity 把 0 号直接设成 (0, 5, 0) m/s；ApplyImpulse 给 1 号 2 N·s 的冲量，Δv = 2 / 1 = 2 m/s；AddForce 给 2 号 480 N 的力，一步 dt = 1/240 s 的 Δv = 480 × (1/240) / 1 = 2 m/s。
cq-s6-p2 = 三个变体做同一件事：建竞技场、声明协议、写三个命令、跑四个 240 Hz 步（正好一个 60 Hz 帧），然后读速度。C 变体是完整的；JNI 变体走 MPSNative；FFM 变体用 Linker 直接下调 C 导出，因为 mps-ffm 本身只提供探针（abi_version、abi_supports_arena），命令环的入口本来就是 mps-core 的 C 导出。每个变体都用两条路径读同一个速度——竞技场热槽里的 linvel_y 和 rigid_body_get_linvel_out——两者必须逐位相同。
cq-s6-p3 = 输出应当是 5、2、2。第三个数最有信息量：480 N 只写了一次，只作用一步，所以是 2 而不是 8；如果它显示 8，说明这个力被积了四步，也就是命令被当成每一步都在写。
cq-s6-p4 = 拒绝计数必须是 0，而且两种读法必须一致；一旦不是，先看 last_error_message。索引漂移的检查也会先失败：body_index 一旦不等于插入顺序里的位置，命令会被拒或者打到别的刚体上，这比速度差一点更难查。
ep-tag = // tutorial · exoplanets
ep-title = 探测一颗系外行星
ep-desc = 四个数字决定一颗行星能不能被看见：由半径比得到的凌星深度、由行星质量与周期得到的视向速度半振幅、由恒星光度得到的宜居带边界，以及决定光曲线形状的碰撞参数。本章用仓库自带的系外行星数据把每一个都算出来，再分清哪些交给引擎去模拟、哪些永远只是算术。
ep-intro = 凌星与视向速度是同一个个两体问题的两个视角，仓库为每个视角各留了一个入口：mps_formula::astrophysics 里的 transit_depth 与 radial_velocity_semi_amplitude，再加上给星光用的 habitable_zone_boundaries。行星自己的半径、质量、周期和倾角来自 mps_formula::exoplanets，宿主恒星的半径与光度来自 mps_formula::galaxy_data。下面每个数字要么是从这两张表里读出来的，要么是旁边那个公式算出来的，没有一个是脱离它们单独引用的文献值。
ep-s1-title = 1. 深度就是半径比的平方
ep-s1-p1 = 凌星是行星穿过恒星圆面时恒星变暗。中凌时被挡掉的比例是 delta 等于 Rp 除以 Rs 的平方，这正是 transit_depth(planet_radius, star_radius) 返回的值：两个参数都是米，planet_radius 允许为 0，star_radius 必须大于 0，任何非有限输入或恒星半径为 0 都会返回 None 而不是一个数。这个入口对轨道一无所知：没有碰撞参数，没有临边昏暗，也没有持续时间。
ep-s1-p2 = TRAPPIST-1 e 的半径是 0.920 个地球半径（exoplanets::EXOPLANETS），它的恒星是 0.1192 个太阳半径（galaxy_data::NEARBY_STARS）。用 EARTH_RADIUS_M 等于 6378100 米、SUN_EQ_RADIUS 等于 695700000 米，就是 5867852 米除以 82927440 米，比值 0.070759，于是 delta 等于 0.0050068，即 5007 ppm。整个测量就这么点：约半个百分点的星光，光度上很容易测到，也正是这个方法发现大多数已知行星的原因。
ep-s1-p3 = 深度是一个比值，不是半径。没有独立已知的恒星半径，5007 ppm 就变不成行星大小，而仓库有意把这两半分开：transit_depth 只做它拿到的两个半径的除法。凹得更深也不等于行星更重：深度量的是面积，质量要到第 2 节才进来。
ep-s2-title = 2. 视向速度半振幅
ep-s2-p1 = 带行星的恒星绕着共同质心转，于是它的谱线每个轨道周期来回移动一次。这个移动的半振幅是 K 等于 (2 pi G / P) 的三分之一次方，乘以 (m_p sin i) 除以 (m_s + m_p) 的三分之二次方，也就是 radial_velocity_semi_amplitude(planet_mass_kg, star_mass_kg, period, inclination)。周期用秒，倾角用弧度而不是度；质量与周期必须有限且为正，违反任何一条都返回 None。
ep-s2-p2 = 对 TRAPPIST-1 e，输入是行星 4.1328e24 千克、恒星 1.7856e29 千克、周期 527127.5 秒、89.793 度换成 1.567183 弧度，答案是 K 等于 1.2076 米每秒，约 120.8 厘米每秒。这是光谱仪必须分辨的尺度：比第 1 节的光度测量难一个量级，所以两种方法是被合起来用，而不是被拿来比较。
ep-s2-p3 = K 量的是 m_p sin i，从来不是单独的 m_p。正面朝向的系（i 接近 0）不管行星多重都没有可测的摆动，侧向的系 sin i 等于 1，给出的就是与数据一致的最小质量。凌星系是例外：光曲线把倾角钉住，质量里不再剩下正弦。双星质量函数 mass_function(period_seconds, semi_amplitude) 把同一个简并写成另一种形式，即 P 乘 K 的三次方除以 2 pi G。
ep-s3-title = 3. 由光度得到的宜居带
ep-s3-p1 = habitable_zone_boundaries(star_luminosity_solar) 只收一个数，即用太阳单位表示的恒星光度，返回一对以天文单位表示的距离。模型只做通量缩放：内边界是 L 除以 1.1 的平方根，外边界是 L 除以 0.53 的平方根，也就是当前太阳常数的那几个常用倍数。光度非正或非有限都返回 None。
ep-s3-p2 = TRAPPIST-1 的光度是太阳的 5.53e-4，所以它的宜居带从 0.02242 au 到 0.03230 au。第 1、2 节那颗行星在 0.02928285 au，正好落在两条边之间。同一个调用用在太阳上返回 0.9535 au 到 1.3736 au，地球自然在 1 au。两条边都随光度的平方根缩，所以带子的宽度也一样，这就是为什么一颗 M 矮星能把整个星系的行星塞进比水星轨道还小的范围里。
ep-s3-p3 = 有三件事这个入口做不到。它不是气候模型：没有反照率、没有大气、没有温室项，两条边给的是入射通量合适的位置，不是已证明有液态水的位置。它不读数据表：exoplanets::EXOPLANETS 里的平衡温度是另一个由观测导出的值，habitable_zone_boundaries 从不碰它。它也不管轨道：偏心率、转轴倾角、潮汐锁定都在它之外。
ep-s4-title = 4. 由碰撞参数画出光曲线
ep-s4-p1 = 仓库里没有任何入口去描述凌星的形状：transit_depth 只是它的底部。形状来自几何。把行星在恒星半径单位下的投影距离记作 z，把行星半径在同一单位下记作 k 等于 Rp 除以 Rs；碰撞参数 b 等于 (a 除以 Rs) 乘 cos i，是轨道能到达的最小 z。z 小于 1 减 k 时行星正好挡住圆面的 k 平方；z 超过 1 加 k 之后就什么都不挡；介于两者之间时，挡掉的是两个圆的重叠面积。
ep-s4-p2 = 对 TRAPPIST-1 e，数字是 a 除以 Rs 等于 52.825、k 等于 0.070759、b 等于 0.190848，所以曲线的底部是 1 减 k 平方等于 0.994993，而且它是真的平的，因为 b 离 1 减 k 还很远。总时长 T14 由轨道切出的弦决定，即 (1 加 k) 平方减 b 平方的平方根除以 a 除以 Rs 再取反正弦：对 6.1 天的轨道是 0.9297 小时，约 56 分钟。代码打印的几个采样点展示的就是进入阶段，那里决定通量的是重叠面积。
ep-s4-p3 = 这个模型是均匀圆面，这也正是它诚实的描述：没有临边昏暗，所以真实的进入段比这个 V 形更圆滑。仓库里没有提供临边昏暗系数的东西，这就是这段代码是宿主代码而不是一次调用的原因。两个后果值得记住：b 大于 1 减 k 的掠凌会失去平底，看起来比半径比给出的更浅；在相位上采样太粗的曲线可能整段错过进入阶段，于是报出一个偏小的深度。
ep-s5-title = 5. 引擎能帮的地方：cosmos 里的行星与恒星
ep-s5-p1 = 上面所有内容都是对观测已经给出的数字做算术。引擎回答的是另一个问题，两个天体在哪里：把恒星注册成 n 体引力源，把行星作为卫星刚体放上它的实测半长轴和该半径处的圆轨道速度，然后走一个轨道周期。同一个场景下面写了三遍：对着 cosmos.h 的 C、对着已发布 JNI 面的 Java，以及对着 FFM 面的 Java；三份都建同样的两个天体。
ep-s5-p2 = 三个程序只在命名方式上不同。C 调 cosmos_world_create、cosmos_fixed_body_builder、cosmos_world_insert_body_as_gravity_source、cosmos_satellite_builder、cosmos_world_insert_body、cosmos_world_step 和 cosmos_body_translation_out。JNI 通过 MPSNative 调同一批入口，名字是 cosmosWorldCreate、cosmosFixedBodyBuilder、cosmosWorldInsertBodyAsGravitySource、cosmosSatelliteBuilder、cosmosWorldInsertBody、cosmosWorldStep 和 cosmosBodyTranslationOut，句柄是 Java 的 long，失败值是 -1，因为 0 是合法句柄。FFM 用 Linker 和 SymbolLookup 手工解析这些 C 名，每个输出指针传一个 MemorySegment，并且先探测 abi_supports_ffm，它返回 struct Bool，所以到达时是一个字节。
ep-s5-note = 两个头文件事实要记住。rigid_body.h 与 cosmos.h 各自定义 struct Bool，所以两个程序都不能在同一个编译单元里同时包含两者：C 例子选 cosmos.h，因为它调的每一个都是 cosmos 入口，第 6 节为公式入口选 rigid_body.h。句柄方面：cosmos_world_insert_body 返回的是打包后的刚体句柄，不是 arena 下标，原值传回去即可。步进的返回值不是布尔：-1 表示世界做了子步进，是成功的，-2、-3、-4 才表示这一步被跳过，panic 哨兵在所有值之下。
ep-s6-title = 6. 纯公式的那一侧
ep-s6-p1 = 第 1 到第 3 节的三个入口同时也发布在 C ABI 里，在生成的 rigid_body.h 中分别是 astrophysics_transit_depth、astrophysics_radial_velocity_semi_amplitude 和 astrophysics_habitable_zone_boundaries。每个都收标量加输出指针，返回 struct Bool：一个单字节结构体，成功时字段 _0 是 1，被拒绝时是 0，原因留在错误槽里，由 last_error_code 报出、由 error_code_name 拼成名字。双输出的入口要么两个都写，要么一个都不写。
ep-s6-p2 = 这些入口来自 mps-core 的 rlib，所以它们出现在链接它的那个 cdylib 的导出表里，和世界入口、cosmos 入口放在一起。任何能调 C 的宿主都够得着，Java 宿主也走第 5 节那条路：用 FFM 按符号名查找。它们不是引擎在摆天体，而是第 1 到第 3 节同一套算术，放在那里是为了宿主不必自己再写一遍。
ep-s6-note = 这三个入口没有静态 Java 包装。MPSNative 里没有任何 astrophysics 方法，所以这一块的 JNI 变体是省略掉而不是编出来的：Java 宿主通过 FFM 按符号名调 C 符号，做法与第 5 节的 FFM 块完全一样，或者干脆自己写这段算术。另外，没有任何 crate 会产出光曲线：第 4 节的碰撞参数、重叠面积和时长按设计就是宿主代码，因为一个点公式不可能知道你让它画的是哪条轨道。
fh-tag = 实战教程 · 宿主集成
fh-title = 同一场仿真，两种宿主：C 基准、JNI 与 FFM
fh-desc = 把同一份世界分别从 C、Java 21（JNI）、Java 25（java.lang.foreign）与 Rust 调用一次：两个 cdylib 各持有哪些符号、版本探针的三问、句柄与结构体在四条边界上的传递约定、错误槽归谁，以及一段并排的“同场景、多宿主”程序。
fh-intro = 本页是 mps 的多语言参考：同一个世界、同一批 C 符号，在 C 里是头和指针，在 JNI 里是 MPSNative 的 Java 方法，在 FFM 里是按名字查出来的下行句柄。三条路都不翻译物理，只翻译边界——所以把它们并排看，边界本身就成了唯一要记住的东西。这里的每个 C 名字都由生成的 rigid_body.h 声明，每个 abi_* 名字都定义在 crates/mps-ffm/src/lib.rs，每个 Java 名字都是 mps-jni 经 jni! 宏导出的 MPSNative 条目。
fh-s1-title = 两个 cdylib，一个世界
fh-s1-p1 = JVM 侧加载的不是一个库。mps_ffm 是探针：版本、能力位、公式层的错误通道，以及几个自检探针，它没有一个 Java_* 符号。libmps 是世界库：Java_org_polaris2023_mps_MPSNative_* 的整张 JNI 表，加上它链接进来的 mps-core 与 mps-cosmos 的全部 C 符号。分工写在两个 crate 的 lib.rs 里，不在部署脚本里。
fh-s1-tab-h1 = 库
fh-s1-tab-h2 = 它定义了什么
fh-s1-tab-h3 = 谁加载它
fh-s1-tab-r1c1 = mps_ffm（crate mps-ffm，cdylib + rlib）
fh-s1-tab-r1c2 = abi_version、abi_supports_ffm、abi_supports_jni、abi_supports_formula_ffi、abi_supports_arena、abi_error_slot_note、abi_formula_ffi_healthcheck、abi_recording_roundtrip_probe、abi_voxel_bake_determinism_probe；last_error_code / last_error_message / last_error_clear / error_code_name 随它链接的 mps-core 一起出现在导出表里。没有一个 Java_* 符号。
fh-s1-tab-r1c3 = 只想问版本、或只直接调用 mps-formula 条目的宿主。它对 JNI 的回答是 FALSE。
fh-s1-tab-r2c1 = libmps（crate mps-jni，[lib] name = "mps"）
fh-s1-tab-r2c2 = Java_org_polaris2023_mps_MPSNative_<entry> 的整张 JNI 表；再加上链接进来的 world_*、rigid_body_*、collider_*、cosmos_*，以及 last_error_*。
fh-s1-tab-r2c3 = 任何要跑仿真的宿主。JNI 宿主只加载这一个文件。
fh-s1-tab-r3c1 = 生成的 C 头（rigid_body.h、cosmos.h）
fh-s1-tab-r3c2 = 声明世界 API。探针的 abi_* 不在任何一个头文件里：mps-ffm 是纯 Rust cdylib，没有生成头，C 宿主自己写三行原型。
fh-s1-tab-r3c3 = C 宿主（链接两个库）与 FFM 宿主（不需要声明，只按名字查符号）。
fh-s1-cap = 四种加载方式：C 用链接器，Java 21 只加载世界库，Java 25 按名字决定问哪个文件，Rust 用 extern 声明后由链接器解析。
fh-s1-p2 = 要点是：探针不是“第二个世界库”，它没有 world_* 入口；世界库也不定义版本和能力位，那些定义都在 mps-ffm 里。FFM 宿主通常先开探针问 abi_supports_ffm，再从世界库取世界符号；如果它只需要探针的三个答案，就只开探针。
fh-s2-title = 版本探针：三问问的是什么
fh-s2-p1 = abi_version 返回 u32，当前值是 5。它覆盖整个符号面，不是某一个 crate：v3 动过宇宙层级与 arena 槽跨距，v4 动过命令协议，v5 引入分段 arena。所以宿主在拿到第一个世界之前先比一次，值不等于自己编译时那个数就停，不要把它当警告。另外两个是能力位：abi_supports_ffm 恒为 TRUE（探针本身就是纯 extern "C" 表面），abi_supports_jni 恒为 FALSE（它不带 Java_* 符号，让宿主不必靠一次加载失败才发现这件事）。
fh-s2-cap = 同一组常量，四种问法。
fh-s2-p2 = 探针另有三个附加符号，只报告事实，因此不参与 ABI_VERSION：abi_supports_formula_ffi（公式层的错误槽从这里可读，v2 起恒为 TRUE）、abi_supports_arena（由 mps-core 的 arena_compiled 回答，而不是探针自己再测一次 cfg，所以探针不会与它报告的实现不一致）、abi_error_slot_note（把按 cdylib 隔离的规则作为字符串导出）。还有两个端到端自检：abi_formula_ffi_healthcheck 返回 ERR_OK 表示公式链真的通；abi_recording_roundtrip_probe 与 abi_voxel_bake_determinism_probe 走真实的 mps-core 入口，用来把“库没链上”和“JNI 层坏了”分开。
fh-s2-p3 = JNI 侧的 abiSupportsFfm 与 abiSupportsJni 不是第二次探测：它们调用 mps-ffm 定义的那两个常量（crates/mps-jni/src/abi/diagnostics.rs 在同一个进程里直接调）。所以把它们读成“探针对 FFM 表面和 Java_* 表面的陈述”，而不要读成“我刚加载的这个库会什么”。要判断一个库是不是 JNI 库，看导出表里有没有 Java_*；要判断它有没有 C 表面，直接调一个 world_* 就够了。版本本身没有这个歧义：abiVersion 返回的就是 ABI_VERSION。
fh-s3-title = 句柄、结构体、输出参数：三条边界，三套约定
fh-s3-p1 = 同一份 rigid_body.h 被四条边界翻译成四种形状。C 保持头文件原样；Java 21 把结构体拆成标量、把指针换成长整型；Java 25 不做任何翻译，所以 MemoryLayout 写错就等于 ABI 写错；Rust 用 #[repr(C)] 对齐同一批结构体。下表是这四套约定的对照。
fh-s3-tab-h1 = 什么在过边界
fh-s3-tab-h2 = C
fh-s3-tab-h3 = JNI
fh-s3-tab-h4 = FFM
fh-s3-tab-r1c1 = 世界句柄
fh-s3-tab-r1c2 = struct WorldHandle *，创建失败返回 NULL。
fh-s3-tab-r1c3 = long：worldCreate 失败返回 0；其他入口收到的旧句柄会先只按地址校验，判为陈旧就按 null 交给 C 入口，让它走自己的失败路径。
fh-s3-tab-r1c4 = ADDRESS：一个段，address() 为 0 即 NULL。
fh-s3-tab-r2c1 = 刚体 / 碰撞体句柄
fh-s3-tab-r2c2 = uint64_t，0 永远不是发出去的句柄。
fh-s3-tab-r2c3 = long，失败一律是 -1，这样 0 仍可以是合法句柄。
fh-s3-tab-r2c4 = JAVA_LONG，与 C 完全一致，0 就是失败值。
fh-s3-tab-r3c1 = 按值结构体（Vec3、Sphere）
fh-s3-tab-r3c2 = 直接按值传，例如 world_create(struct Vec3)。
fh-s3-tab-r3c3 = 拆成 3 或 4 个 double；JNI 表面上不存在结构体参数。
fh-s3-tab-r3c4 = 一个 group layout 作为参数类型，传持有该布局的段。
fh-s3-tab-r4c1 = 按值返回的一字节结构体（Bool）
fh-s3-tab-r4c2 = struct Bool，用 ._0 读取，Bool_TRUE / Bool_FALSE 是两个宏。
fh-s3-tab-r4c3 = boolean，由 jboolean（一个字节）承载。
fh-s3-tab-r4c4 = StructLayout(JAVA_BYTE) 作为返回类型，因此下行句柄的第一个参数是 SegmentAllocator。
fh-s3-tab-r5c1 = 输出参数
fh-s3-tab-r5c2 = T *out，存储由调用方提供。
fh-s3-tab-r5c3 = long 地址：自己分配缓冲，把 address() 传过去。
fh-s3-tab-r5c4 = ADDRESS：交出一个可写段，函数就往里写。
fh-s3-cap = 同一个插入动作，四种返回约定。
fh-s3-p2 = 两条边界上的失败哨兵是相反的，这不是笔误：C 用 0（NULL，或未发出的句柄），JNI 统一用 -1，因为在 Java 侧 0 是合法句柄，而 C 用 0 表示失败。FFM 看到的是 C 的约定，所以读 -1 的代码不能直接搬到 FFM 上。另外，JNI 入口会在把句柄交给 C 之前做一次只查地址的校验（null、对齐、是否仍登记在活集合里），判为陈旧就以 null 进入 C 的失败路径，而不是把一个野指针送下去——野指针在 JNI 里是访问违例，catch_unwind 接不住。
fh-s4-title = FFM：按值传入，按引用（或按分配器）取出
fh-s4-p1 = FFM 没有绑定层，所以每个参数的传递方式都由 FunctionDescriptor 决定，规则只有三条：group layout 出现在参数位置就是按值传入；出现在返回位置就是按值返回，此时下行句柄的第一个参数是 SegmentAllocator，返回值是装着结构体的段；指针是 ADDRESS，你交出的段就是它写的地方。struct Bool 是第四种情况：它也是 group layout，所以连“返回一个字节”都要走分配器。
fh-s4-cap = 一个 Vec3 的四种走法：按值进、按值出、按引用出，以及 Rust 里的按值传参。
fh-s4-p2 = 内存这一侧只有两条规矩。第一，结构体参数的对齐由 Rust 的 repr(C) 决定，struct Vec3 是三个 f64，所以交给它的指针必须 8 字节对齐——Arena.allocate(VEC3) 默认就给 8 字节，手写 24 时也要显式给第二个参数。第二，按引用的输出不会替你分配：段是你的，长度和生命周期也是你的，函数只写 sizeof(T) 个字节。
fh-s4-p3 = 如果手上只有一个 long 地址（例如刚从 JNI 侧传过来），用 MemorySegment.ofAddress(addr) 包一层再交给 ADDRESS 参数；要读它还得 reinterpret 出长度：FFM 的段默认不知道自己有多大，读 NUL 结尾的字符串常用 reinterpret(Long.MAX_VALUE)，读定长缓冲就用真实长度。
fh-s5-title = 错误槽：从报错的那个库读
fh-s5-p1 = 有些入口没有返回值可用：world_step 返回 void，world_destroy 也返回 void，被拒绝的 dt 或第二次销毁只能通过错误槽告诉你。槽是线程局部的，因此不会串线程；它同时是按 cdylib 隔离的，所以一个 JVM 里同时加载 mps_ffm 与 libmps 就有两个槽。规则只有一句：从报错的那个库读。abi_error_slot_note 把这句规则作为字符串导出，正是给探针和日志用的。错误码一共七个，error_code_name 给出静态名字，last_error_message 返回的指针是借来的，下一次报错调用就失效。
fh-s5-tab-h1 = 代码
fh-s5-tab-h2 = 含义
fh-s5-tab-r1c1 = 0
fh-s5-tab-r1c2 = ERR_OK：槽是干净的。成功调用也可能把它清回这里，不要靠“没被清过”判断成功。
fh-s5-tab-r2c1 = 1
fh-s5-tab-r2c2 = ERR_NULL_POINTER：空指针，包括被 JNI 判为陈旧后按 null 处理的句柄。
fh-s5-tab-r3c1 = 2
fh-s5-tab-r3c2 = ERR_INVALID_ARGUMENT：参数值不合法，例如 dt 不在 (0, 1]、重力非有限、句柄未对齐。
fh-s5-tab-r4c1 = 3
fh-s5-tab-r4c2 = ERR_NOT_FOUND：句柄本身合法，但世界里已经没有这个对象。
fh-s5-tab-r5c1 = 4
fh-s5-tab-r5c2 = ERR_CAPACITY：容量上限，例如容量低于允许范围或超过 arena 上限。
fh-s5-tab-r6c1 = 5
fh-s5-tab-r6c2 = ERR_UNSUPPORTED：这个构建没有编进所需实现，例如没有 arena 时的 world_*arena* 入口。
fh-s5-tab-r7c1 = 6
fh-s5-tab-r7c2 = ERR_INTERNAL：跑完了但结果违反契约；ffi_guard 把 panic 也归到这里（"internal panic"）。
fh-s5-cap = 同一个被拒绝的 dt，四种读法。
fh-s5-p2 = 注意 FFM 那段的每一行：worldStep 与 last_error_code 都从同一个 SymbolLookup 里取。如果 last_error_code 从探针的 lookup 里取，读到的就是探针那个槽——它上一次说话可能是 abi_voxel_bake_determinism_probe，于是你会看到一个与本次调用无关的 0。JNI 侧同理：abiLastErrorCode 与 -1 是两条不同的通道，前者说原因，后者只说这次没拿到句柄。
fh-s6-title = 同一个场景，两个宿主
fh-s6-p1 = 场景固定：一个世界（重力 -9.81），一个动态球（半径 0.5 m，离原点 10 m），每步 1/60 s 走 240 步，结束时读一次 y，然后销毁。C 是基准；Java 21、Java 25 与 Rust 调用的是同一批符号，所以四份程序读到的 y 必须一致——不一致就说明边界翻译错了，而不是物理错了。
fh-s6-cap = 同一场景：C 基准、JNI 宿主、FFM 宿主。
fh-s6-p2 = 四份程序只有边界不同。C 用结构体和指针；Java 21 用 MPSNative 的方法，失败是 -1，读位姿要么拿一个新的 double[] 要么传地址；Java 25 没有声明，布局就是接口，失败是 0；Rust 用 extern "C" 声明同一批符号，结构体按 #[repr(C)] 对齐。注意三种宿主都没有“重新编译世界”这一步：它们进的是同一个 libmps、同一张符号表。
fh-s6-cap2 = 构建与运行：两个 Java 宿主各需要什么。
fh-s6-p3 = 最后三件事。第一，两个 cdylib 可以同时加载，但错误槽互不可见；一个宿主如果两条路都用，就为每条路各留一份读槽的代码。第二，如果 FFM 宿主只需要版本答案，只开 mps_ffm 就够了，不必为了一个 int 加载世界库。第三，把销毁契约当作验收：对同一个指针再 world_destroy 一次，会在错误槽里留下 ERR_INVALID_ARGUMENT 而不是崩溃（活世界登记表的作用），JNI 与 FFM 路径看到的是同一个答案。
lb-tag = // 教程 · 兰伯特拦截
lb-title = 兰伯特拦截：一次冲量飞上转移弧
lb-desc = 给定目标器在固定飞行时间后的位置，用二体兰伯特解求出转移弧，把拦截器一次点火送上这条弧，再在 cosmos 世界里量出到达脱靶量。
lb-intro = 兰伯特问题问的是这样一件事：给定两个位置矢量与中间的飞行时间，求连接它们的二体弧以及两端的速度。本章把这条弧用在拦截上：目标器在 7 000 km 圆轨道上，拦截器落后它 20 度、在同一圆轨道上，两者速度相同，所以滑行永远不会缩短这段距离；拦截器要在 1800 s 后到达目标器届时的位置。求解在公式层完成，飞行在世界里完成：C 程序只包含 cosmos.h，因为它需要的点火入口在那里，而兰伯特求解器没有 C 出口，两个发布头又各自 typedef 了 struct Bool，不能进同一个编译单元。
lb-s1-title = 1. 飞行时间方程
lb-s1-p1 = 输入只有四个量：起点 r1、终点 r2、飞行时间 dt 与引力参数 mu；输出是出发速度 v1 与到达速度 v2。第一步是转移角：r1 与 r2 的夹角给出 delta_nu，两点连成的弦给出兰伯特常数 A = sin(delta_nu) sqrt(r1 r2 / (1 - cos delta_nu))。A 的符号跟着 sin(delta_nu) 走，所以长弧（转移角大于 pi）上它是负数；那不是错误，是几何。
lb-s1-p2 = 求解器不直接迭代速度，而是迭代一个无量纲变量 z。z 的几何含义是半长轴的倒数乘上通用反常量的平方：z 大于零是椭圆弧，等于零是抛物弧，小于零是双曲弧。给定 z，斯坦普夫函数给出 c2 与 c3，随后 y = r1 + r2 + A (z c3 - 1) / sqrt(c2)，x = sqrt(y / c2)，飞行时间方程就是 t = (x^3 c3 + A sqrt(y)) / sqrt(mu)。求解就是让 t(z) 等于给定的飞行时间：牛顿法从 z = delta_nu 的平方出发（这条猜测对圆弧精确），导数用柯蒂斯给出的解析式，c3 接近零时改用前向差分。
lb-s1-p3 = 收敛之后，弧的形状由两个系数定下：f = 1 - y / r1 与 g = A sqrt(y / mu)，于是 v1 = (r2 - f r1) / g；gdot = 1 - y / r2 给出 v2 = (gdot r2 - r1) / g。求解器在 c2 不大于零、y 小于零、导数不可用，或五十步内残差仍大于 max(1e-6, 1e-6 dt) 时返回 None，绝不交出一条没收敛的弧，所以调用方用 expect 接住失败是安全的。
lb-s1-p4 = 第五条输入是分支，不是数值：prograde 为 true 时转移角取 acos(r1 . r2 / (r1 r2))，落在零到 pi 之间，也就是短弧；为 false 时取 2 pi 减去这个角，走同一个圆锥曲线的另一半。两点相同、飞行时间相同，两条弧的速度却完全不同：本页这套几何上短弧是 1289.9395 m/s，长弧是 14837.6362 m/s，因为长弧要求拦截器几乎反向飞出去。
lb-s1-note = 收敛判据是时间，不是位置：残差要小于 max(1e-6, 1e-6 dt) 秒，本页 dt 为 1800 s 时就是 1.8e-3 s。乘上到达速度 7936.7775 m/s，落点因此有一条 14.286 m 的带；脱靶量不要读得比这条带更细。
lb-s2-title = 2. 一次算例
lb-s2-p1 = 几何完全对称，方便核对：目标器在 7 000 km 圆轨道上，t = 0 时位于 x 轴正方向；拦截器在同一圆轨道上落后 20 度，位置是 (6577848, -2394141) m，速度 (2580.9022, 7090.9706) m/s，速率 7546.0533 m/s。飞行时间取 1800 s，目标器的圆在这段时间里走过 n_t dt = 1.940413702 rad，即 111.1775 度，于是瞄准点是 (-2528811, 6527259) m，转移角 131.1775 度。
lb-s2-p2 = 解给出的出发速度是 (1499.2994, 7793.8783) m/s，速率 7936.7775 m/s；到达速度是 (-7761.4217, -1659.1476) m/s，速率同样是 7936.7775 m/s。两端速率相同不是巧合：起点与终点半径相等时，弧在两个端点上的能量相同，解也必须给出同一个速率，这是一条免费的算式自检。
lb-s2-p3 = 弧本身是 a = 7832065 m、e = 0.1899422 的椭圆，周期 6898.04 s，近地点 6344425 m，远地点 9319705 m。近地点比目标器的圆低 655575 m：这条快速弧用高度换速度，拦截器先下潜、再从下方穿上来，而不是贴着 7 000 km 的圆走。
lb-s2-p4 = 飞行时间是设计量，不是观测量。交会对接一章愿意先等 5992.15 s 的相位，再用 54.4841 m/s 的两次点火完成转移；这里不等待，1800 s 就把 20 度补上，代价是 1289.9395 m/s。把飞行时间放长，冲量就下去，代价是目标器走得更远、转移角更大。冲量里只有 390.7242 m/s 是速率，其余是方向：出发时速度抬离当地水平 9.1111 度，到达时又低进来 9.1111 度，合起来是 18.22 度的速度转向。
lb-s2-th1 = 量
lb-s2-th2 = 数值
lb-s2-th3 = 来源
lb-s2-r1 = 转移角 delta_nu
lb-s2-r2 = 目标器在飞行时间里走过的角
lb-s2-r3 = 出发速度 v1
lb-s2-r4 = 冲量，即 v1 减去当前速度
lb-s2-r5 = 到达速度 v2
lb-s2-r6 = 转移弧的椭圆
lb-s2-r7 = 求解器容差落成的落点带
lb-s3-title = 3. 公式层的那次求解
lb-s3-p1 = C 程序不能自己解这道题，原因有两层。第一层是头文件：cosmos.h 与 rigid_body.h 各自 typedef 了 struct Bool，同一个编译单元包含两者会直接冲突，所以一个程序只能选一个头。第二层是表面：rigid_body.h 里确实有一个兰伯特入口 space_lambert_time_elliptic，但它接收 mu、半长轴、alpha、beta 与圈数，返回椭圆弧的飞行时间，是一条按元素算的公式，不是从两个位置矢量出发的状态求解器；真正的求解器只存在于公式层。
lb-s3-p2 = 下面这段就是那次求解：先按几何算出瞄准点，再对同一条弧求两个分支，最后把冲量写成 v1 减去拦截器已有的圆速度。它打印的五个数就是 C 程序里常量的来源，包括 V1X 与 V1Y。
lb-s3-p3 = 读输出时看三件事。速率 v1 与 v2 相等，说明两端的半径相等、解自洽。冲量 1289.9395 m/s 大于速率差 390.7242 m/s，差额是速度方向那次 18.22 度的转动。长弧的 14837.6362 m/s 说明分支不是细节：同样的两点与飞行时间，可以贵出一个数量级。
lb-s3-p4 = 把这些数抄进 C 程序是这一页唯一的手工搬运，也是它的边界：换一套几何、换一个飞行时间，就要重新跑这段求解，否则世界里的弧与常量就不再是同一条弧。C 程序打印的瞄准点与目标器走过的角度可以用来发现抄错，因为它们由 n_t 与半径算出，与求解器无关。
lb-s4-title = 4. 世界里的冲量与脱靶量
lb-s4-p1 = C 程序只做一件事：把求解器的弧飞出来。世界建成 1 s 步长、Yoshida4 积分，地球按 0 阶质点参与，所以动力学就是这条二体弧。瞄准点用平均角速度算出，不读任何未来状态；冲量按实测速度补齐；点火走 cosmos_apply_body_burn，滑行 1800 步，最后一次位置读数给出脱靶量。判定用 100 m 的限值，它远大于 14.286 m 的容差带，所以它查的是分支、瞄准点与点火方向有没有搞错，而不是最后几厘米。
lb-s4-p2 = JNI 版本省掉了点火这一步，原因在表面而不在语言：cosmos 的 JNI 表面既没有点火入口，也没有给天体设速度的入口，建体、插入、步进与读回都在，但没有一条能把速度写进已有刚体的方法。所以计划被放进唯一接受速度的地方：cosmosSatelliteBuilder。用 v1 在起点建出来的刚体，与先建在圆速度上再点一次火是同一个状态，质量取点火后的 960.572 kg；二体弧不读质量，这里取真实值只是为了让打印对得上。真正的点火在 C 与 FFM 版本里。
lb-s4-p3 = FFM 版本不需要单独的入口层：同一个 cdylib 导出的 C 符号按名字查出来就能调，所以它调到的正是与 C 完全相同的 cosmos_apply_body_burn。程序先用 abi_supports_ffm 确认这份库确实是纯 extern C 表面（struct Bool 只占一个字节，按 JAVA_BYTE 收），再把 struct Vec3 写成 24 字节的 group layout 按值传进去，冲量的质量流仍按平均质量规则反解。失败哨兵也换了一层：C 的插入返回 0，JNI 层把它翻成 -1，因为 0 是合法的句柄；缺哪个导出，异常里就报哪个名字。
lb-s4-p4 = 脱靶量的两个来源要分开看。一是求解器的时间残差：1.8e-3 s 的容差乘上 7936.7775 m/s 就是 14.286 m；二是积分器，1 s 步长的四阶辛积分在这条弧上远小于前者。所以打印出的脱靶量落在米级以内，换一个积分器也几乎不动；如果它跳到几十米，先怀疑常量抄错或分支搞反，而不是怀疑世界。
lb-s4-note = 冲量与推进剂不是同一个东西。cosmos_apply_body_burn 会真的把质量烧掉：1500 kg 烧掉 539.4280 kg，剩 960.5720 kg，所以以 m/s 下计划时必须反解质量流；arena 的 ApplyImpulse 不耗质量，用它飞同一条弧，飞行器的质量会一直停在点火前的值。
lb-s5-title = 5. 易错点
lb-s5-li-1 = 分支是选择，不是默认值：prograde 传错，这套几何上的冲量从 1289.9395 m/s 变成 14837.6362 m/s，而世界里的弧仍然会落在瞄准点上，脱靶量甚至一样小，判定查不出来，只有冲量能查出来。
lb-s5-li-2 = 瞄准点是目标器届时的位置。用当前位置瞄准，1800 s 后差的是目标器在这段时间里走过的弦长 2 r sin(theta / 2) = 11550037 m，不是几十米。
lb-s5-li-3 = 收敛判据是时间，不是位置：1.8e-3 s 的残差乘上到达速度就是 14.286 m 的落点带。把脱靶量读到厘米级没有意义，那不是求解器的分辨率。
lb-s5-li-4 = 转移弧不是目标器的圆：近地点 6344425 m，比圆低 655575 m，拦截器在路上会下潜，别把这段当成同高度滑行。
lb-s5-li-5 = 速率匹配不是速度匹配。到达时速率只差 390.7242 m/s，矢量差却是 1289.9395 m/s，因为两端的速度方向都偏离当地水平 9.1111 度。
lb-s5-li-6 = 两个发布头各有一个 typedef struct Bool，所以 C 程序只包含 cosmos.h，公式层从 Rust 调。rigid_body.h 里的 space_lambert_time_elliptic 是按元素给飞行时间的入口，不是这一页需要的状态求解器，别把它当成替代。
lb-s5-li-7 = 冲量不是推进剂：点火入口会耗质量，以 m/s 下计划就必须反解质量流，否则下一次点火的起始质量是错的；arena 的 ApplyImpulse 不耗质量，两者不能混着算。
ro-tag = 实战教程 · 洛希极限
ro-title = 洛希极限下的潮汐瓦解
ro-desc = 一颗近掠火星的彗星：公式层给出的流体与刚体洛希极限、cosmos 中的接近轨道，以及把瓦解交给 core 中颗粒彗星的交接——并在跨越处写明 crate 边界。
ro-intro = 本章跨越两个世界之间的依赖边。mps-cosmos 判定卫星在哪里被潮汐撕碎；mps-core 拥有接收碎块的颗粒体。mps-cosmos 不能依赖 mps-core，因此两个 crate 之间没有任何调用：本页先算出极限、飞完接近段、读出跨越的那一帧，再把明确的数字交给第二个世界。下面每个入口都是两个生成头文件或 MPSNative 的已发布符号，每个数字要么由这些入口返回，要么由本页打印的常量推出。
ro-s1-title = 1. 一次调用给出两个极限
ro-s1-p1 = astrophysics_roche_limit 接收主天体半径与平均密度、次天体密度，以及两个输出指针：流体极限写进第一个，刚体极限写进第二个。两者都是主天体半径乘以密度比的立方根，系数 2.44 与 1.26 由公式层发布。参数非有限或非正时它以 ERR_INVALID_ARGUMENT 拒绝，输出指针为空时以 ERR_NULL_POINTER 拒绝，拒绝时两个输出都不会被写入。
ro-s1-p2 = 这两个系数对应两种不同的天体。1.26 是 2 的立方根：在这个距离上，横跨天体的潮汐加速度等于它自身的表面重力，因为 2 除以 1.26 的立方是 1.0003。2.44 是流体的惯用值，而在那个距离上同一比值只有 2 除以 2.44 的立方，即 0.1377：流体在表面重力被彻底压过之前很早就变形并抛掉质量。这就是为什么同一颗彗星的流体极限在 16449 km，而刚体极限在 8494 km。
ro-s1-p3 = 对火星而言，内置表中的半径是 3396190 m，GM 是 4.282837362e13，平均密度因此是 3910.8 kg/m3。密度 500 kg/m3 的彗星于是得到 1.6449e7 m 的流体极限和 8.4943e6 m 的刚体极限。卫星表中的火卫一（Phobos）一行给出的轨道半长轴是 9.376e6 m，正好夹在两者之间：刚体在那里存活，流体不能。第 2 节的报告会返回同样两个数字，因为世界包装调用的就是这个函数。
ro-s2-title = 2. cosmos 中的接近轨道
ro-s2-p1 = cosmos 不接收密度，它接收一个世界。cosmos_world_set_central_body 指定内置表中的一个天体，5 是火星，cosmos_world_add_celestial 装入它的引力场。报告的主天体半径与 GM 随之来自该条目，平均密度则按 GM 除以 G 再除以球体积重新算出。次天体密度仍由调用方给出，因为刚体自身不携带密度。
ro-s2-p2 = 彗星就是一个卫星构建器：质量、位置、速度、半径。从 2.0e7 m 处以 1270 m/s 的切向速度出发，得到 1.6041e7 m 的半长轴、0.2468 的偏心率、1.2082e7 m 的近拱点，周期 61682 s。这个近拱点在流体极限之内、刚体极限之外，所以场景里既有一次跨越，也有一个作为整体仍能存活的刚体；跨越本身发生在 1.6449e7 m，那里彗星速度为 1592.9 m/s。
ro-s2-p3 = cosmos_roche_limit_for 写入 RocheLimitReport 的四个字段并返回 ERR_OK，两个标志就是以上一步留下的位形所做的跨越判断。它的文档明确说明这次调用不改变推进：它只是查询，所以标志翻转时世界里没有任何东西会反应，把标志变成事件的是上面那个循环。失败时报告不写输出，因此只在 ERR_OK 之后读取它。
ro-s3-title = 3. 交接：数字，而不是指针
ro-s3-p1 = 依赖方向在这里显形。mps-cosmos 依赖 mps-arena 与 mps-formula，从不依赖 mps-core，因此从空间世界到颗粒求解器没有任何调用。也没有东西可调：mps-core 没有潮汐入口，颗粒体的重力只是一个常量向量，均匀场只能平移一团颗粒，不能拉伸它。潮汐是调用方自己的模型，由报告和轨道算出来。
ro-s3-th1 = 物理量
ro-s3-th2 = 来源
ro-s3-th3 = 交接时的取值
ro-s3-r1c1 = 流体洛希极限
ro-s3-r1c2 = RocheLimitReport.fluid_roche_limit
ro-s3-r1c3 = 1.6449e7 m
ro-s3-r2c1 = 刚体洛希极限
ro-s3-r2c2 = RocheLimitReport.rigid_roche_limit
ro-s3-r2c3 = 8.4943e6 m
ro-s3-r3c1 = 彗星密度（调用方给定）
ro-s3-r3c2 = cosmos_roche_limit_for 的 secondary_density
ro-s3-r3c3 = 500 kg/m3
ro-s3-r4c1 = 跨越时的彗星状态
ro-s3-r4c2 = cosmos_body_translation_out、cosmos_body_linvel_out
ro-s3-r4c3 = r = 1.6449e7 m，v = 1592.9 m/s
ro-s3-r5c1 = 局部重力
ro-s3-r5c2 = GM 除以 r 的平方
ro-s3-r5c3 = 0.1583 m/s2
ro-s3-r6c1 = 横跨 2 km 的潮汐加速度
ro-s3-r6c2 = 2 GM R 除以 r 的立方
ro-s3-r6c3 = 3.849e-5 m/s2
ro-s3-r7c1 = 一小时后的相对速度
ro-s3-r7c2 = 潮汐加速度乘以 3600 s
ro-s3-r7c3 = 0.1386 m/s
ro-s3-r8c1 = 颗粒云中的颗粒数
ro-s3-r8c2 = granular_particle_count
ro-s3-r8c3 = 2109
ro-s3-p2 = 这八行就是本场景中两个 crate 之间的全部接口；后四行是调用方做的算术，因为没有 crate 发布它们。请把它们当成拷贝而不是视图：颗粒云里没有任何东西指回彗星刚体，销毁任一个世界都不会动到另一个。
ro-s3-p3 = 还有两件事实把交接围住。颗粒云同样没有自引力：颗粒靠 DEM 接触刚度与摩擦维持在一起，而不是靠彼此吸引，所以速度场把它打开时它会散开，而不是重新塌缩。其次，C 接口甚至无法放进同一个翻译单元，因为两个已发布头文件都 typedef 了 struct Bool；C 宿主只能把场景拆成一个 cosmos 程序和一个 core 程序，在两者之间传递这些数字。JVM 接口没有这个限制，因为 Java 没有 struct Bool。
ro-s3-note = 跨越是一个决策输入，不是一个事件。inside_fluid_limit 翻转时两个世界都不会触发任何东西，头文件也直说洛希查询不改变推进。把标志变成事件的是第 2 节那个循环，而本页的循环在那里停下，因为交给颗粒体这件事是调用方的模型，不是引擎的。
ro-s4-title = 4. core 中由颗粒构成的彗星
ro-s4-p1 = core 世界把彗星当作颗粒体接收：granular_create 接收一个重力向量和四个接触参数，granular_add_particle 逐颗追加位置、速度、质量与半径。重力向量取跨越半径处的场，指向火星的 0.1583 m/s2，而且它是均匀的：每颗颗粒得到同样的加速度，所以它只平移这团颗粒，别的什么都不做。真正拆开彗星的是交接写入的速度。
ro-s4-p2 = 彗星是半径 2 km、密度 500 kg/m3 的球，质量 1.6755e13 kg。2109 颗颗粒排在 17×17×17、间距 250 m 的格点上，每颗 7.945e9 kg；接触半径取 120 m，略小于间距的一半，而单颗颗粒按密度折算的半径会是 156 m，所以这个格点只是粗糙替身，重点在计数而不在堆积。速度场对偏移是线性的：潮汐加速度乘以一小时窗口，外缘 0.1386 m/s，朝向火星一侧取负。
ro-s4-p3 = granular_step 推进这一个体并返回 struct Bool；world_step 也会推进每个颗粒体，所以同一帧里两者都做会让颗粒云推进两次。步长取 0.5 s：8e9 kg 的颗粒挂在 1e9 N/m 的弹簧上，接触周期约 18 s，半秒足够分辨，7200 步正好是一小时模拟时间。
ro-s4-p4 = 计数是最后一块。granular_particle_count 给出颗粒云大小，未知 id 用 u32::MAX；granular_read_particles 在容量为 0 时也返回真实总数，这就是颗粒一章用过的两段式探测。没有破碎入口，也没有聚类入口：本页把离开彗星原始轮廓的颗粒定义为一个碎片，轮廓从当前质心量起，于是均匀平移被消掉，只有交接速度起作用。要把颗粒再归并成更大的碎块，是调用方对同一缓冲区的又一遍处理。
ro-s5-title = 5. 四种语言里的同一个交接
ro-s5-p1 = C 程序只是 core 这一半：单独的翻译单元，只包含 rigid_body.h，跨越处的数字以常量形式从 cosmos 那一半抄进来，并用一颗颗粒代替 2109 颗的循环，因为两个头文件不能共处一个文件。两个 Java 程序各自是一个进程：mps-jni 的 cdylib 同时带有两个世界的符号，所以 JNI 与 FFM 都不必把交接拆开。
ro-s5-note = 哪里缺了什么。JNI 接口没有为 astrophysics_roche_limit 发布 Java 名，那是纯公式的两输出指针入口：在 Java 里两个极限来自 cosmosRocheLimitFor，即世界包装，它在 Rust 里调用的正是同一个公式，但返回的是 24 字节报告而不是两个指针。FFM 接口两半都能到，但没有为 RocheLimitReport 生成包装，所以代码块手工写出 24 字节布局，两个 double 加两个单字节 Bool 再加六字节填充，并在第一次调用前探测 abi_supports_ffm。
ro-s5-p2 = 两个读取收尾：granular_particle_count 给出碎片数，granular_read_particles 给出位置。第 4 节打印的碎片是一小时后落在轮廓之外的颗粒，这个数字是调用方的定义，不是引擎的结果。Java 版本停在计数上，因为生成颗粒的循环就是第 4 节已经展示的那一个。
sl-tag = 实战教程 · 睡眠
sl-title = 睡眠刚体与大世界
sl-desc = 在 builder 上打开 can_sleep，把 Sleep 与 WakeUp 两条命令写进共享命令环，再对一个一万刚体的场景测量十秒内的清醒数：一次区域唤醒、一次冲量，以及一份能算出来的预算。
sl-intro = 睡眠不是全局开关：它是每个刚体的一个标志、一对速度阈值和一个计时器，再加共享命令环上的两个编号。这一页的重点是预算——一个一万刚体的场景，绝大多数在睡，被测量、被有意唤醒、被算价。
sl-s1-title = 一个开关和一只计时器
sl-s1-lead = can_sleep 只是 builder 上的一个开关：在 build 之前设好，这个刚体之后要么可以睡，要么永远不睡。此后只需要三个调用——rigid_body_sleep、rigid_body_wake_up、rigid_body_is_sleeping——它们的 _flag 变体把同一个答案按一个字节返回。
sl-s1-thresholds = 这个开关背后的规则有三个已发布的默认值：刚体最远点的速度低于 0.05 米每秒、角速度低于 0.5 弧度每秒，并保持 0.5 秒，就允许入睡。每步的门槛比较的是位移漂移的一半与阈值乘 dt，所以求解器的位置修正也算运动：在 1/60 秒下一步的漂移必须小于 1.667 毫米。有碰撞体的刚体把角速度折进同一条点速度检查，0.5 弧度每秒这一条只对没有碰撞体的刚体生效。
sl-s1-strong = rigid_body_wake_up 的强唤醒标志是这一对里唯一的参数：强唤醒把计时器清零，普通唤醒保留原值。命令环上的 WakeUp 永远是强唤醒。rigid_body_sleep 相反，它把计时器钉在上限，所以手动睡下的刚体一直具备资格，直到有东西把它叫醒——睡前的一次瞬移不会触发漂移门槛，把它留在被模拟的状态里。
sl-s1-never = 有两种方式说永远不睡：在单个 builder 上设 can_sleep 为假，或者对整个世界调用 world_apply_runtime_settings 并把 enable_sleeping 传 0，后者把每个刚体的两条阈值都设成 -1 并把它们全部唤醒。这个调用也正是插入一批刚体之后要再做一次的检查：新刚体保留自己的 builder 设置，全局调用只覆盖已经存在的对象。
sl-s1-error = 三个调用都返回 Bool，而失效的句柄返回假，同时把 ERR_NOT_FOUND 写进错误槽。同一个槽能区分空世界（ERR_NULL_POINTER）与刚体确实不存在。
sl-s2-title = 命令环上的 Sleep 与 WakeUp
sl-s2-lead = Sleep 是编号 7，WakeUp 是编号 6，和施力、设位姿用的是同一套 64 字节命令协议。两条都不带参数：目标刚体就是 body_index 那个字，七个 f64 槽位被忽略。
sl-s2-layout = 一个槽 64 字节：cmd_type 在 0，body_index 在 4，a0 到 a6 在 8。body_index 是竞技场索引而不是句柄，宿主靠竞技场发布的句柄映射在两者之间换算。被应用的命令会唤醒它指向的刚体，唯一的例外是 Sleep 本身：它是唯一一条让刚体留在睡梦里的命令。
sl-s2-drain = 排空发生在 world_step 里，所以槽位在下一步之前对仿真不可见。失败靠两个数字可见而不是静默：宿主必须在 header flags 的 16 到 32 位声明命令协议版本 3，否则每条命令都会被拒；步进之后要读 header 偏移 124 上的累计拒绝计数，而不是假设它为零。
sl-s2-java = Java 宿主用 MemorySegment 写同样的八个字节，所以 JNI 宿主和 FFM 宿主跑同一段 Java，谁都没有为命令环加包装方法。先看 header flags 的第 0 位：分段竞技场必须通过分段访问器逐段映射，而不是一次 reinterpret。
sl-s3-title = 一万刚体的场景，用算术说话
sl-s3-lead = 一个数组装下一万个刚体，尺寸的选择让这一节的每个数字都是对已发布常量做算术，而不是一次跑分。
sl-s3-geometry = 场景是 50 乘 50 座塔，每座四块 0.8 米的立方体，塔间距 2 米，于是 x 与 z 取 -49 到 49 之间的奇数，占 98 米见方。每座塔从地面以上 0.6 米开始下落，落到一个没有父刚体的半空间上；半空间没有刚体，因此不属于任何岛。
sl-s3-islands = 一座塔就是一个岛：四块立方体互相接触，而地面不算成员，因为固定刚体和没有父刚体的碰撞体都不是岛成员。于是有 2500 个岛，每座塔四个接触对——内部三个，加底部对地面一个——整个场景约一万个接触对。这个数字后面要用：一次区域唤醒会扫过它们。
sl-s3-latency = 入睡不是瞬时的。0.6 米的下落要开根号一点二除以九点八一，得 0.35 秒，在 1/60 秒下约 21 步；之后还要在两条阈值之下待满 0.5 秒，也就是 30 步。所以第一次入睡落在第 51 步附近，1.0 秒那次采样应该已经读到零个清醒体。
sl-s3-memory = 睡眠不改变任何分配。每个刚体保留 144 字节的槽、64 字节的冷记录和 96 字节的碰撞体记录，合计 304 字节，所以一万个刚体是 3 040 000 字节，约 2.90 MiB，睡着醒着都一样。这里的程序没有创建命令环：它不调用 world_create_shared_arena。
sl-s4-title = 清醒数就是预算
sl-s4-lead = 清醒数是宿主自己量出来的：ABI 没有清醒刚体计数器，rigid_body_is_sleeping_flag 才是那个查询。每 30 步采样一次，并和流水线计时一起打印，后者是引擎自己对这一帧花在哪里的回答。
sl-s4-cost = 这个循环对自己代价是诚实的：每次采样一万次调用，每次都要过一次世界门，所以每 30 步采样一次就是每半秒一万次带门的调用。那是测量的成本，不是仿真的成本；如果它出现在计时里，就把采样放稀。
sl-s4-arithmetic = 成本模型是若干项之和，每一项都与清醒集合成正比：会动的刚体的广相维护、岛构建、清醒刚体之间的窄相接触对，以及求解迭代数乘清醒刚体数。默认四次求解迭代，这个场景的十秒是 600 步，最有用的比例是清醒数比总数：静止时为零，冲量之后是 4，一次 5 米区域唤醒之后是 64，也就是一万个刚体的 0.64%。接触对按同一比例缩放：16 个岛里的 64 个刚体大约 64 个接触对，而整个场景是一万个。
sl-s4-ram-title = 睡眠省 CPU，不省内存
sl-s4-ram = 睡着的刚体保留自己的刚体槽、碰撞体槽和广相代理。它不再支付的是求解器、窄相和 CCD，因为求解器的资格表只按清醒岛重建。照此做预算：一万个刚体占 2.90 MiB，睡着时每步几乎不花钱，但插入的开销和内存早在构建时就已经付掉了。
sl-s4-timings = world_get_pipeline_timings 写七个 f64：update、广相、窄相、岛构建、求解器、CCD、合计。除非库带 profiler 特性编译，它们全是零，所以先看返回数量是不是 7，再相信其中任何一个数。
sl-s5-title = 唤醒一片，然后打一下
sl-s5-lead = 唤醒一个刚体有三条路，它们并不等价：一条唤醒一个岛，一条唤醒一个球并让它保持清醒，还有一条只推动你已经唤醒的刚体。没有任何一条是「被撞醒」。
sl-s5-region = world_wake_region 就是把 world_set_region_active 设成启用，它返回被翻过来的睡眠刚体数。它先按球查询选人，再对当前接触对做一遍扫描，把与已选刚体接触的每一个都拉进来——一跳，同一遍扫描内完成。本场景 2 米间距下这一跳什么也加不进来，所以以 (0, 1.6, 0) 为心、5 米为半径的球覆盖 16 座塔：距离平方不超过 25 的那些格点，5 与 1 那一圈是 26，被排除。共 64 个刚体。
sl-s5-island = 冲量才是那条小瀑布：rigid_body_apply_impulse 唤醒目标刚体，而唤醒睡眠岛里的任何一个刚体都会唤醒整个岛，并给每个成员做一次强计时器重置。所以对底部那块立方体的一次调用让四个刚体醒来、四个时钟归零；冲量是 1.2 牛秒，作用在 0.512 千克的立方体上，得到 2.34 米每秒。
sl-s5-contact = 接触唤不醒任何东西。求解器的资格表只按清醒岛重建，所以睡着的刚体没有条目，一侧清醒的接触对会被当成撞墙来解。一个新接触对开始接触时不会发出唤醒调用；只有被移除的碰撞体、被修改的碰撞体以及关节链接会唤醒自己的伙伴。指望一堆东西自己塌开是等不到的：要么唤醒区域，要么自己逐个唤醒。
sl-s5-impulse = 给被唤醒的那块立方体一推，看它滑多远：默认摩擦 0.5，它会在 2.34 的平方除以二乘零点五乘九点八一之后停下，也就是 0.56 米，远不到与下一座塔之间的 1.2 米。清醒数因此回到零，而不是蔓延到整张网格。
sl-s5-persistent = 区域是持续状态，不是一次调用：每一步 world_step 都会重新应用每个到了步进间隔的区域，启用时唤醒覆盖范围内的刚体，停用时让它们睡下。所以那 64 个刚体只要区域还在就保持清醒；把同一个圆心和半径设成停用，它们会立刻睡下并一直睡着。这也是最便宜的预睡眠：对一片道具区建一个停用区域，它们就始终不进岛。
sl-s5-budget = 这一页的预算规则：唤醒一次很便宜，之后是每步的账单。一个启用区域每步要付一次空间查询加一次覆盖范围内的唤醒，并且禁止范围内的一切睡眠，所以只覆盖你真正在看的范围。
sl-s6-title = 完整程序，四种表面
sl-s6-lead = 同一个程序四种表面：C ABI、MPSNative 上的 Java 21 声明、直接用 Linker 查同名符号的 Java 25 宿主，以及一份 extern 声明的 Rust 宿主。它们打印同样的二十个采样。
sl-s6-arc = 把这些打印读成一条曲线，而不是一次跑分：0.5 秒时一万个全醒（塔还在下落），1.0 秒起为零，3 秒的冲量之后为四，约 4 秒再回零，7.5 秒起区域启用时为 64，9.5 秒区域停用后为零。哪一次采样对不上，最常见的原因是有刚体从未同时满足两条阈值。
sl-s6-jni = JNI 版是同一个程序，名字用已发布的那些：C 的蛇形命名换成驼峰，Bool 换成 Java 的 boolean，句柄一律是 long。需要的声明列在代码块开头，也就是配方页已经展示的那些，加上睡眠与区域相关的几条；这一页没有为它发明任何名字。
sl-s6-ffm = FFM 版按名字解析同一批符号。它先探测 abi_supports_ffm，由探针库回答这个表面是不是纯 extern C，然后按路径打开世界库，因为探针库里没有刚体入口。struct Bool 占一个字节，按单字节 group layout 传；Vec3 是 24 字节按值传；区域入口返回普通 int。
sl-s6-omitted = 有一处表面是故意缺的：命令环在 Java 两种宿主上都没有方法，所以组里这四个程序都用直接入口驱动睡眠，而第 2 节把命令环当字节来写。环对四种宿主都仍然可用——它是内存，不是符号——Sleep 之所以存在，是因为它只要一次 64 字节的写入，而一次世界调用要过门。
nav-group-tutorials-host = 宿主集成
nav-tutorial-black-hole-merger = 双黑洞并合
nav-tutorial-exoplanet = 系外行星探测
nav-tutorial-roche = 洛希极限
nav-tutorial-lambert = Lambert 拦截
nav-tutorial-ffm-host = JNI 与 FFM 宿主
nav-tutorial-sleep = 睡眠与大规模世界
nav-tutorial-command-ring = 命令环与固定步长
# --- neutron star tutorial, section 7 of the black-hole/balloon/tear chapters, experiment binaries ---
nav-tutorial-neutron-star = 双中子星与脉冲星
bm-s7-title = 7. 从圆轨道到 ISCO
bm-s7-p1 = 第 6 节的程序只走四圈圆轨道。`crates/mps-test/examples/black_hole_merger_dump.rs` 加入领头阶辐射反作用：每一步读出间距 a 与相对速度，写出 t、a、f_gw、410 Mpc 处的应变以及两个天体的位置，然后按 da/dt = -(64/5) G^3 m1 m2 M / (c^5 a^3) 把相对速度乘以 1 - |da/dt| dt / (2a)。之后再按质量比重新分配速度，总动量保持为零。运行止于史瓦西 ISCO：a_ISCO = 6 G M / c^2 = 575.901 km，此时 f_gw = 67.647 Hz。
bm-s7-p2 = CSV 表头为 `t_s,a_km,f_gw_hz,strain,x1_km,y1_km,x2_km,y2_km,v_rel_kms`。第一行是第 2 节的轨道：1297.656 km、20.000 Hz、410 Mpc 处应变 5.546683e-22。最后一行是 823 步、0.823000 s 之后的 575.410 km、67.734 Hz、1.250880e-21。它比公式窗口 t_c(20 Hz) - t_c(ISCO) = 0.845441 - 0.032797 = 0.812644 s 多 0.010356 s；这一差异来自离散时间步对圆轨道施加阻尼时注入的少量偏心率，不是数值相对论波形。
bm-s7-p3 = 运行：`cargo run --release -p mps-test --example black_hole_merger_dump`，它会写出 `target/merge/black_hole_merger_frames.csv`，包含每一步的 `t_s`、间距、`f_gw_hz`、应变以及两个天体的位置。
bm-s7-note = 示例使用显式速度 Verlet 路径。对两个都在动的 n 体源，Yoshida4 会把另一个源固定在步初位置：在当前树上，同一组 20 Hz 轨道 100 步后会增长到 1549.061 km，而 Verlet 保持教程给出的值（600 步后 1297.659 km、81533.881 km/s）。这是引擎侧有待修复的限制，不是物理本身的性质。
ns-tag = // 教程 · 双中子星
ns-title = 双中子星旋近：四极阻尼、脉冲星时钟与引擎能跟到哪一步
ns-desc = 两颗 1.4 倍太阳质量的中子星在一个 cosmos 世界里从 100 Hz 旋近到 ISCO；公式层给出啁啾质量、并合时间、脉冲星自转减速诊断、多普勒频移与表面红移。
ns-intro = 本章把引擎实验 `neutron_star_binary_dump` 与公式层对照起来，使同一对双星同时成为一台脉冲星。引擎回答两颗星在哪、运动多快；公式层回答射电望远镜会看到什么。两边都不构造状态方程或磁层。
ns-intro-note = 这里全部是点质量四极近似加闭式脉冲星标量。旋近在 ISCO 截止（2.8 倍太阳质量时为 24.808 km），刚好在两个 12 km 半径的 24 km 接触间距之外；没有并合残骸、中微子辐射或磁制动。
ns-s1-title = 1. 从 100 Hz 到 ISCO
ns-s1-p1 = 初始圆轨道间距由开普勒第三定律给出：f_gw = 100 Hz 时 a = (G M / (pi f_gw)^2)^(1/3) = 155.571 km，相对速度 48,873.963 km/s。示例 `neutron_star_binary_dump` 每步按圆轨道 Peters–Mathews 公式把相对速度乘以 1 - |da/dt| dt / (2a)，保持质心速度分配，止于史瓦西 ISCO：a_ISCO = 6 G M / c^2 = 24.808 km（f_gw = 1,570.372 Hz）。
ns-s1-p2 = dt = 2e-5 s 的显式 Verlet 路径一共跑 107,926 步、2.158520 s，对应公式窗口 t_c(100 Hz) - t_c(ISCO) = 2.159513 - 0.001396 = 2.158117 s。最后一行导出数据为 a = 24.773 km、f_gw = 1,573.737 Hz，10 Mpc 处应变为 2.236451e-21；第一行为 155.571 km、100.000 Hz、3.561267e-22。示例写出 target/merge/neutron_star_binary_frames.csv 并打印脉冲星诊断。
ns-s2-title = 2. 脉冲星自转减速诊断
ns-s2-p1 = `mps_formula::high_energy_astro` 把周期及其导数变成三个观测量：特征年龄 P/(2 Pdot)、自转减速光度 4 pi^2 I Pdot / P^3，以及偶极表面磁场 sqrt(3 mu_0 c^3 I P Pdot / (32 pi^3 R^6))，采用标准转动惯量 1e38 kg·m² 与 12 km 半径。
ns-s2-p2 = 对蟹状星云量级脉冲星（P = 33 ms，Pdot = 4.2e-13 s/s），这些函数给出年龄 1.245e3 yr、光度 4.614e31 W、表面磁场 2.180e8 T；对回收毫秒脉冲星（P = 2 ms，Pdot = 1e-19 s/s）给出 3.169e8 yr、4.935e28 W、2.619e4 T。这些是自转减速标量，不是射电光变曲线；双星里的两颗星按 1.4 倍太阳质量点质量建模，并不等同于这里引用的具体脉冲星。
ns-s3-title = 3. 多普勒计时与表面红移
ns-s3-p1 = 33 ms 脉冲星的自转频率约为 30.3 Hz；视线速度会让观测频率按 f_obs = f_src / sqrt((1 - beta)/(1 + beta)) 移动（接近时；远离时为倒数）。示例为 +x 方向的观察者记录 `doppler1`，视线速度取 v_los = u1.x；整个旋近过程中该比值在 0.873359 到 1.13915 之间变化。同一个函数是 `mps_formula::relativity::relativistic_doppler_longitudinal`。
ns-s3-p2 = 表面引力红移 `gravitational_redshift(1.4 Msun, 12 km, G)` 为 0.23519：表面发出的光被拉伸 23.5%。引擎的 N 体世界不会把该红移作用到时钟上，因此这列是公式层观测量；CSV 的时间轴是平直空间轨道的坐标时间。
ns-s4-title = 4. 完整程序，四种宿主
ns-s4-p1 = 下面的程序从 100 Hz 圆轨道出发，走 400 步、每步 1e-5 s（4 ms，约为 0.02 s 轨道的五分之一），每 100 步打印一次间距与相对速度，并在程序内重算脉冲星诊断与表面红移——当前树里这些公式入口都没有 C 或 JNI 包装。
ns-s4-p2 = 预期的轨道行：每次打印 sep 155.571 km、v_rel 约 48,873.9 km/s（速度的最后几位会随 Verlet 的微小径向振荡漂移）。预期诊断：P 33 ms -> 年龄 1.245e3 yr、L 4.614e31 W、B 2.180e8 T；P 2 ms -> 3.169e8 yr、4.935e28 W、2.619e4 T；表面红移 0.23519。
ns-s4-p3 = 世界用轨道积分 1 = Verlet，而不是 2 = Yoshida4。对两个都在动的 n 体源，Yoshida4 会把另一个源固定在步初位置并漂移（黑洞教程第 7 节给出测量）；Verlet 保持教程给出的圆轨道间距。
ns-s4-note = 构建链接：C 与 JNI 宿主链接 mps-jni cdylib（`-l:libmps.so`，Windows 下为 mps.dll）；FFM 宿主打开同一个 cdylib 并检查 `abi_supports_ffm`。用到的 JNI 方法是 `cosmosWorldCreate`、`cosmosSatelliteBuilder`、`cosmosWorldInsertBodyAsGravitySource`、`cosmosWorldStep`、`cosmosBodyTranslationOut`、`cosmosBodyLinvelOut` 和 `cosmosWorldDestroy`。
bl-s7-title = 7. 实验二进制
bl-s7-p1 = 前面章节手工放置调用；`crates/mps-test/examples` 下有两个二进制把气球实验端到端跑完，且不需要宿主语言：`balloon_collision_dump` 让脆性气球落向地面并把粒子与边导出到 `target/merge/balloon_frames.csv`（行格式 `P,frame,body,index,x,y,z` 与 `E,frame,body,a,b`），`balloon_sweep` 做参数扫描并打印 tear/speed/edges 列。两者在 `core` 特性下直接使用 `mps_core`。
bl-s7-p2 = 在工作区根目录运行：`cargo run --release -p mps-test --example balloon_collision_dump`（用 `BALLOON_CSV` 覆盖输出路径）以及 `cargo run --release -p mps-test --example balloon_sweep`。前者写出 CSV，后者打印扫描表；两者都不需要额外工具。
bl-s7-p3 = 这四个实验（气球、气球扫描、实心球、实心撕裂）就是旧 fast-interaction 分支发布的那一批；移植时把 `chunks_exact` 换成 `as_chunks`，并清理了死局部变量。
tr-s7-title = 7. 实心实验
tr-s7-p1 = `crates/mps-test/examples` 下另外两个二进制走体积实心路径：`solid_ball_dump` 让两个实心四面体球碰撞，并写出 `target/merge/solid_ball_frames.csv`（`P,frame,body,index,x,y,z` 与 `T,frame,body,a,b,c`）；`solid_split_dump` 找出官方撕裂路径生成的每个碎片并按母体一侧分组，额外写出 `B,frame,body,parent` 行到 `target/merge/solid_split_frames.csv`。两者只使用 `mps_core` 与 `core` 特性。
tr-s7-p2 = 示例运行：`cargo run --release -p mps-test --example solid_split_dump` 等；每个示例按上一段的格式写出 CSV，每帧每个粒子或四面体一行。
tr-s7-p3 = 官方撕裂示例读回的是撕裂回调创建的真实碎片刚体，所以画面展示的是引擎的真实输出，而不是重新模拟的副本；这正是上文所述碎片镜像的实战对应物。
# --- three-body tutorial ---
nav-tutorial-three-body = 三体 8 字形轨道
tb-tag = // 教程 · 三体 8 字形
tb-title = 三体 8 字形轨道：等质量、一个周期解，以及能保持形状的积分器
tb-desc = 三个等质量太阳质量天体在 cosmos 世界里沿 Chenciner–Montgomery 8 字形轨道运动；示例 `three_body_dump` 让它与一个平移了 1e-6 个长度单位的孪生世界一起跑三个周期，并把两套轨迹写入 CSV。
tb-intro = 这是第三个空间实验：在圆轨道双星和它的旋近之后，同一套 N 体相互吸引被用于真正的三体构型。8 字形是等质量天体的已知周期解；示例测量引擎在三个周期内保持它的程度，以及一个极小初始平移如何传播。尺度选得使引擎的 10 s 最大步长仍能分辨轨道。
tb-intro-note = 全部是牛顿点质量引力加一个速度 Verlet 步。该轨道是周期测试案例，不是对真实恒星系统的断言；0.01 AU 的长度单位和 5 s 步长是数值设置。示例并排运行孪生世界，并把两套轨迹写入 CSV。
tb-s1-title = 1. 初始条件与单位
tb-s1-p1 = 在 G = m = 1 单位下，8 字形解为 x = (±0.97000436, ∓0.24308753), (0, 0)，v = (∓0.466203685, ∓0.43236573), (0.93240737, 0.86473146)。质量单位取 1 M_sun、长度单位取 0.01 AU 时，时间单位为 sqrt(L^3 / (G M_sun)) = 5022.57 s（1.395 h），速度单位 297.851 km/s，周期 6.32591398 个时间单位 = 8.8256 h。
tb-s1-p2 = 示例用这些初始位置与速度创建三个 n 体引力源，并以 `OrbitIntegration::Verlet`、dt = 5 s 推进。在该步长下 6,354 步覆盖一个周期，19,064 步覆盖写入 CSV 的三个周期。长度单位取 0.01 AU 而不是 1 AU，是为了让 dt = 5 s 只占周期的一小部分，同时仍低于引擎的 10 s 步长上限。
tb-s2-title = 2. 能量、动量与积分器
tb-s2-p1 = 归一化能量 E = Σ(1/2 |v_i|^2) - Σ 1/|r_i - r_j|，动量 P = Σ v_i，两者都用上面的单位。初始能量为 -1.287141991766。三个周期后名义运行的 |ΔE| 约 1.54e-12、|P| 约 3.76e-14；平移后的孪生世界也同样。示例在运行后打印这些数。
tb-s2-p2 = 步进路径在该引擎中很重要：对三个都在动的 n 体源，Yoshida4 会把其他源固定在步初位置，同一步长下三体运行比 Verlet 漂得更快。双星章节（黑洞教程第 7 节与中子星教程）解释同一限制；示例和四宿主程序都用轨道积分 1 = Verlet。
tb-s3-title = 3. 三个周期后的 1e-6 平移
tb-s3-p1 = 孪生世界把第一个天体的 x 平移 1e-6 个长度单位（1.496 km），其余完全相同。其初始能量与名义解相差 1.212e-6（归一化单位）。三个周期后两套位置的最大差为 3.681e-5 个长度单位，即 55.07 km，同时两套能量都保持在初始值约 1.5e-12 以内。因此在当前尺度下 8 字形仍是干净的周期轨道；实验测量的是小扰动的增长，而不是混沌地破坏轨道。
tb-s3-p2 = `cargo run --release -p mps-test --example three_body_dump` 把名义与平移后的坐标写入 target/merge/three_body_frames.csv（单位 km；表头 `t_s,x1_km,y1_km,x2_km,y2_km,x3_km,y3_km,p1x_km,...,p3y_km`；`TB_CSV` 可覆盖路径）。
tb-s4-title = 4. 完整程序，四种宿主
tb-s4-p1 = 下面的四个宿主程序从同一个 8 字形解出发，以 5 s 步长推进 900 步（4500 s，约为周期的 14%），Verlet 步进，每 300 步打印归一化能量与第一天体的位置。只用 cosmos C ABI；能量辅助函数用读回的位置与速度重算同一个求和。
tb-s4-p2 = 第 300、600、900 步的预期行：E = -1.287142354428, -1.287142693000, -1.287142092653；天体 1 = (1,588,737.1 km, -159,712.7 km), (1,614,553.3 km, 49,028.8 km), (1,540,401.5 km, 257,199.0 km)。初始能量为 -1.287141991766。各宿主在打印位数上一致；Verlet 的能量误差是振荡的，不是每一步都为零。
tb-s4-p3 = 世界参数：dt = 5 s、8 次求解迭代、0 个 ccd 子步、轨道积分 1 = Verlet、1 个 verlet 子步、软化 0.0。示例运行的三周期数据在第 3 节；这个四宿主程序是简短、可直接抄写的版本。构建链接与 JNI 名称同中子星教程：`cosmosWorldCreate`、`cosmosSatelliteBuilder`、`cosmosWorldInsertBodyAsGravitySource`、`cosmosWorldStep`、`cosmosBodyTranslationOut`、`cosmosBodyLinvelOut`、`cosmosWorldDestroy`，FFM 宿主另用 `abi_supports_ffm`。
tb-s4-note = 与双星示例一样，这是牛顿引力加辛步进。更小的 dt 会减小能量振荡（示例已用 5 s；1 s 步长是四分之一，能量误差约小 16 倍）。8 字形是检验积分器对称性与守恒性的好案例，不是碰撞或并合案例。
# --- performance and high-rise tutorials ---
nav-group-tutorials-performance = 性能实战
nav-tutorial-performance = 性能与规模测试
nav-tutorial-highrise = 高楼跌落
pf-tag = // 教程 · 性能实战
pf-title = 性能实战：从一万个落体到 Vulkan 流体路径
pf-desc = 用刚体自由落体示例测 10,000 个刚体、扫描线程数、跨过百万级门槛，并通过可加载 GPU 栈测量 f64 Vulkan 流体阶段。
pf-intro = 本章把基准测试变成可复现的实战流程。示例都用 cargo run --release，并显式写出预热步数；下面的数字来自 Intel Core i7-8750H（6 核 12 线程）、16 GB 内存、Windows 10 与 rustc 1.100.1。换一台机器，绝对值会不同，但原因相同：内存带宽、接触、帧内串行部分以及 f64 设备路径。
pf-intro-note = 除非标明范围，所有时间都是墙钟、单次运行。GPU 契约 v2 没有 rigid 阶段，所以刚体的 GPU 环境行只是加载了 GPU 库的 CPU 运行；只有流体行真正使用了设备。
pf-s1-title = 1. 10,000 刚体自由落体装置
pf-s1-p1 = free_fall_bench 在 25×20×20、间距 3 m 的格点上创建 10,000 个 1 kg 动态刚体，重力 (0, -9.81, 0)，无地面、无接触，全部保持唤醒。可选球碰撞体是每个刚体上的 0.5 m 半径球；3 m 间距保证它们永不相碰。运行格式为 free_fall_bench [bodies] [measured_steps] [warmup_steps] [variant]；variant 为 none、colliders 或 both，默认 10000 600 60 both。设置 FF_NO_SCALING=1 可跳过多出的 1,000 刚体对照。
pf-s1-p2 = 600 个计时步（dt = 1/60 s，预热 60 步，共 11 s 仿真）的两次运行：无碰撞体 15.93 与 16.64 ms/步（1.59–1.66 µs/刚体·步）；带球碰撞体 23.31 与 29.48 ms/步（2.33–2.95 µs）。创建 10,000 个刚体耗时 17–27 ms。1,000 刚体对照在无/有碰撞体时分别为 1.04–1.25 ms 与 1.61–1.71 ms。11 s 后两种情况下第 0 号刚体都读到 vy = -107.91 m/s、dy = -593.73 m，说明重力积分一致。
pf-s1-note = 10,000 个刚体时无碰撞体运行接近实时：600 步（10 s）在 9.6–10.0 s 内完成，而带球碰撞体需要 14–18 s。10,000 刚体的无碰撞体成本约为每个刚体·步 1.6 µs；即使没有接触，碰撞管线也会再加约一半。
pf-s2-title = 2. 线程数：并行工作在哪里
pf-s2-p1 = world_step 使用 rapier 的 parallel 特性和共享 rayon 线程池。线程池大小在进程启动时由 RAYON_NUM_THREADS 或 MPS_CORE_THREADS 决定；在第一次并行操作之前也可以调用 mps_core::rapier::parallel 的 set_thread_count(n)（C 侧函数是 parallel_set_thread_count 与 parallel_thread_count）。逐刚体的力计算只有超过 PAR_MIN_ITEMS = 128 个刚体才会切到线程池，所以小场景保持串行。
pf-s2-p2 = 下表比较 10,000 到 1,000 万刚体时的 1 线程与 12 线程。范围表示两次运行，只有单个值时表示一次运行。无接触自由落体的并行工作很少；带碰撞体和接触密集的场景收益更明显。
pf-s2-t1-h1 = 工作负载
pf-s2-t1-h2 = 1 线程
pf-s2-t1-h3 = 12 线程
pf-s2-t1-h4 = 观察
pf-s2-t1-r1c1 = 10,000 刚体，无碰撞体
pf-s2-t1-r1c2 = 9.9–14.1 ms
pf-s2-t1-r1c3 = 8.9–9.4 ms
pf-s2-t1-r1c4 = 1.1–1.5×，噪声大
pf-s2-t1-r2c1 = 10,000 刚体，球碰撞体
pf-s2-t1-r2c2 = 23.8–24.2 ms
pf-s2-t1-r2c3 = 15.8–16.2 ms
pf-s2-t1-r2c4 = 约 1.5×
pf-s2-t1-r3c1 = 1,000,000 刚体，无碰撞体
pf-s2-t1-r3c2 = 1,139.66 ms
pf-s2-t1-r3c3 = 1,170.22 ms
pf-s2-t1-r3c4 = 本次运行没有收益
pf-s2-t1-r4c1 = 1,000,000 刚体，球碰撞体
pf-s2-t1-r4c2 = 1,384.51 ms
pf-s2-t1-r4c3 = 1,223.64 ms
pf-s2-t1-r4c4 = 约 13%
pf-s2-t1-r5c1 = 10 × 1,000,000，无碰撞体
pf-s2-t1-r5c2 = 1,119.9 ms/世界
pf-s2-t1-r5c3 = 1,015.4 ms/世界
pf-s2-t1-r5c4 = 约 10%
pf-s2-p3 = 第一轮扫描还测了 2、4、6 线程：无碰撞体为 14.24、16.71、11.21 ms，带球碰撞体为 36.35、18.65、16.67 ms。两个注意点：在这台 Windows 机器上，10,000 刚体无碰撞体在完全相同的运行之间可以差 40%（例如 1 线程 14.05 vs 9.94 ms），且 2 线程带碰撞体是明显离群值；1M 无碰撞体的一次运行在 12 线程下也反而更慢。多测几次并同时报告中位数，不要只报最好看的均值。
pf-s3-title = 3. 百万与千万刚体：内存墙
pf-s3-p1 = 超过 10,000 个刚体后，示例切换到立方格点（side = ceil(cbrt(bodies))）：1,000,000 用 100×100×100。5 个计时步加 2 个预热步时，创建耗时 1.20–1.80 s。无碰撞体的单步均值是 1,139.66 ms（1 线程）、1,170.22 ms（12 线程）、1,021.57 ms（GPU 环境）；每个刚体·步 1.02–1.17 µs。峰值工作集 1.61–1.62 GB。每个刚体都带球时单步均值 1,223.64–1,384.51 ms（1.22–1.38 µs/刚体·步）。
pf-s3-p2 = 尝试过单世界 10,000,000：free_fall_bench 10000000 2 1 none。峰值工作集达到 8.49 GB，运行十余分钟后仍停留在建体阶段；可用物理内存降到 0.68 GB，只能停止进程。按每个刚体约 1.6 KB 估算，10M 需要约 16 GB，也就是整台机器。按 1M 线性放大，10M 单步约 10.2–11.7 s，但这只是估算，不是实测。
pf-s3-p3 = 这台机器上可行的千万级测试是：同一配置下顺序运行 10 个 1,000,000 刚体世界，每个世界 2 个计时步加 1 个预热步。10 个世界的建体总耗时分别为 11.61 / 11.48 / 11.35 s（1 线程 / 12 线程 / GPU 环境）；每个世界的单步均值为 1,119.9 / 1,015.4 / 1,010.5 ms，20,000,000 刚体·步的计时总计 22.40 / 20.31 / 20.21 s（0.893 / 0.985 / 0.990 M 刚体·步/s）。这只能说明吞吐量：它不是单个 10M 世界。
pf-s4-title = 4. GPU 路径：f64 Vulkan 流体
pf-s4-p1 = 可加载 GPU 契约是版本 2，只实现流体 pair 阶段和软体 strain limiter；没有 rigid 阶段，所以上面的刚体行从未使用设备。用 cargo build --release -p mps-gpu -p mps-vulkan 构建分发器与后端，然后设置 MPS_GPU_LIB、MPS_GPU_BACKEND_LIB 与 MPS_GPU_BACKEND=vulkan。cargo test -p mps-test --lib gpu:: 在这台机器上 50 个测试全部通过（含设备 parity）；设备是 NVIDIA GeForce GTX 1060，Vulkan，f64，workgroup 64，驱动 70.112.0。不设这些变量时，流体会以 CPU 原因码 10 回退到 CPU。
pf-s4-t1-h1 = 粒子数
pf-s4-t1-h2 = CPU ms/步
pf-s4-t1-h3 = GPU ms/步
pf-s4-t1-h4 = CPU/GPU
pf-s4-t1-r1c1 = 512
pf-s4-t1-r1c2 = 0.489
pf-s4-t1-r1c3 = 1.038
pf-s4-t1-r1c4 = 0.47×
pf-s4-t1-r2c1 = 1,728
pf-s4-t1-r2c2 = 1.239
pf-s4-t1-r2c3 = 1.923
pf-s4-t1-r2c4 = 0.64×
pf-s4-t1-r3c1 = 4,096
pf-s4-t1-r3c2 = 3.692
pf-s4-t1-r3c3 = 8.342
pf-s4-t1-r3c4 = 0.44×
pf-s4-t1-r4c1 = 32,768
pf-s4-t1-r4c2 = 32.669
pf-s4-t1-r4c3 = 62.313
pf-s4-t1-r4c4 = 0.52×
pf-s4-t1-r5c1 = 1,000,000
pf-s4-t1-r5c2 = 1,020.456
pf-s4-t1-r5c3 = 1,929.997
pf-s4-t1-r5c4 = 0.53×
pf-s4-p2 = 流体示例把 CPU 运行的 GPU 模式设为 OFF，把设备运行设为 AUTO 且阈值 0；两者使用相同的立方晶格、0.5 m 光滑半径、2000 气体常数、1000 静止密度、0.05 粘度与 dt = 1/60 s。所有尺寸与 CPU 参考的最大相对差都是 0.000e0（容差 1e-12）。在这条 f64 路径上，GTX 1060 在每个测试尺寸都慢于 CPU，包括一百万个粒子（每步 1.02 vs 1.93 s）；设备路径在这里的用处是数值正确性，不是加速。
pf-s5-title = 5. 报数前的检查清单
pf-s5-p1 = 用 release 构建，计时前先预热，只用 Instant 包住 world_step（不含创建、CSV 写入或回读）；计时时关闭任何 CSV 导出；线程数在第一次并行调用前或通过环境变量设置；每个线程数独立进程；多跑几次并同时报告中位数、P95 与均值。记录刚体数、碰撞体变体、线程数、内存峰值与机器配置。
pf-s5-p2 = 这些数字不包含：单世界 10M 单步耗时、刚体 GPU 路径、自由落体场景中的多关节或软体工作。接触密集的高楼场景是另一章；两个 1M 世界并不能替代一个 10M 世界。永远读取后端报告与错误码，不要猜哪条路径真正运行了。
hri-tag = // 教程 · 高楼跌落
hri-title = 300 m 高楼四周的 10,000 个胶囊：一个接触密集的刚体场景
hri-desc = highrise_fall_bench 让 10,000 个人形胶囊从 300 m 高楼四面外墙跌向地面半空间，测量线程扫描并写出轨迹 CSV。
hri-intro = 自由落体没有接触，这个场景有。塔楼是固定的 20×20×300 m 长方体，地面是 y = 0 的半空间，10,000 个刚体各是一个 70 kg、1.75 m 的胶囊，分布在四面外墙的 100 层上。碰撞与接触求解开启后，单步成本和线程扩展都与无接触基准很不一样。
hri-intro-note = 这是合成的刚体场景：每个刚体一个胶囊，不是多关节布娃娃。它不使用 GPU 路径（契约 v2 没有 rigid 阶段），也没有破坏效果。数字来自 Intel i7-8750H（6 核 12 线程）上一次 540 步运行。
hri-s1-title = 1. 手工搭建场景
hri-s1-p1 = 塔楼 100 层、每层 3 m；四面墙每面 25 个刚体，所以 100×4×25 = 10,000 个。胶囊由 0.65 m 半段与 0.225 m 半径组成（高 1.75 m、宽 0.45 m）；其表面距墙面 0.125 m，中心的离地高度为 2.0 m + 3.0 m×楼层。每个刚体带 3 m/s 水平外向初速度，角速度为零。地面摩擦 0.6，塔楼 0.7，胶囊 0.45，恢复系数 0.05；所有刚体 can_sleep = false。
hri-s1-p2 = 模拟 540 步 × 1/60 s = 9.0 s。顶层从 299 m 出发，约 7.8 s 落地，所以最后一秒包含地面接触与堆积相互作用。世界没有阻尼，除重力外没有外力。
hri-s1-p3 = 改几何时有两个细节：沿墙间距要大于一个胶囊直径（0.45 m），墙外偏移要保持为正，否则第一次接触会碰到塔楼而不是地面。楼体碰撞体是普通长方体，可以换成空心或更细的形状而不改动刚体循环。
hri-s2-title = 2. 线程扫描
hri-s2-p1 = 用 release 构建并改变 RAYON_NUM_THREADS。HF_NO_CSV=1 把 CSV 写入器从计时循环中移除；单步计时只包住 world_step。每个线程数在独立进程中运行 540 步。
hri-s2-p2 = 单步均值从 1 线程的 102.0 ms 降到 12 线程的 39.9 ms；9 s 仿真的总耗时从 55.1 s 降到 21.5 s。中位数与 P95 的改善大于均值（中位数 82.7 -> 30.4 ms，P95 211.4 -> 76.5 ms），因为所有配置的最大单步仍约 500 ms。
hri-s2-t1-h1 = 线程数
hri-s2-t1-h2 = 单步均值
hri-s2-t1-h3 = 540 步总计
hri-s2-t1-h4 = 加速比（均值）
hri-s2-t1-r1c1 = 1
hri-s2-t1-r1c2 = 102.046 ms
hri-s2-t1-r1c3 = 55.105 s
hri-s2-t1-r1c4 = 1.00×
hri-s2-t1-r2c1 = 2
hri-s2-t1-r2c2 = 65.210 ms
hri-s2-t1-r2c3 = 35.214 s
hri-s2-t1-r2c4 = 1.56×
hri-s2-t1-r3c1 = 4
hri-s2-t1-r3c2 = 48.343 ms
hri-s2-t1-r3c3 = 26.105 s
hri-s2-t1-r3c4 = 2.11×
hri-s2-t1-r4c1 = 6
hri-s2-t1-r4c2 = 43.611 ms
hri-s2-t1-r4c3 = 23.550 s
hri-s2-t1-r4c4 = 2.34×
hri-s2-t1-r5c1 = 12
hri-s2-t1-r5c2 = 39.890 ms
hri-s2-t1-r5c3 = 21.541 s
hri-s2-t1-r5c4 = 2.56×
hri-s2-p3 = 加速会饱和：6 线程已经达到 2.34×，12 线程只再增加约 9%。步间重叠仍受串行接触建立与簿记限制。所有线程数的末态相同：y 在 [0.203, 3.344] m，8,346 个刚体低于 1.5 m，没有负 y；最小 0.203 m 是胶囊侧躺在地面上。
hri-s3-title = 3. CSV 与观察重点
hri-s3-p1 = 每 6 步写出每个刚体一行，列为 t_s、body、side、x_m、y_m、z_m。540 步得到 91 帧、910,000 行数据（约 31.6 MB），位于 target/merge/highrise_frames.csv。HF_NO_CSV=1 跳过它，HF_CSV 改路径。
hri-s3-p2 = side 列 0 西、1 东、2 北、3 南。这些行就是普通 CSV，外部工具可以画运动；示例本身只打印计时与最终 y 范围，不附带渲染器。
hri-s4-title = 4. 变体与限制
hri-s4-p1 = 可以尝试：改变楼高或楼层数（想让刚体数仍为 10,000 就保持乘积不变）、改胶囊质量或摩擦/恢复系数、为顶层刚体开启 CCD，或用复合碰撞体做更像人的形状。地面半空间与固定塔楼让场景足够确定，可以比较线程数；但刚体胶囊仍是单个凸形状。
hri-s4-note = 记住自由落体章节的内存规则：10,000 个胶囊只需几十 MB，但 1,000,000 个刚体约需 1.6 GB，10,000,000 个约需 16 GB。如果增大层数或体量，先看工作集再测。

# --- 经典实验教程 ---
nav-group-tutorials-classic = 经典实验
nav-group-tutorials-modern = 近代物理与前沿
nav-group-tutorials-frontier = 前沿装置与极端条件
nav-group-tutorials-applied = 通识与前沿基础
nav-group-tutorials-supplement = 实验补遗
nav-tutorial-kinematics = 运动学与动力学
nav-tutorial-gravitation = 万有引力与天体力学
nav-tutorial-oscillation = 振动与波动
nav-tutorial-rotation = 刚体转动
nav-tutorial-collision = 碰撞与动量
nav-tutorial-hydrodynamics = 流体力学
nav-tutorial-materials = 摩擦与材料力学
nav-tutorial-advanced-rotation = 高级转动
nav-tutorial-fluid-laboratory = 流体实验
nav-tutorial-advanced-materials = 高级材料
nav-tutorial-vibration-wave = 振动与波
nav-tutorial-engineering-mechanics = 工程力学
nav-tutorial-everyday-mechanics = 生活化力学
nav-tutorial-modern-physics = 近代物理
nav-tutorial-magnetic-resonance = 磁共振与光谱
nav-tutorial-condensed-matter = 凝聚态与材料
nav-tutorial-nuclear-particle = 核与粒子
nav-tutorial-optics-frontier = 光学与前沿
nav-tutorial-extreme-conditions = 极端条件
nav-tutorial-quantum-information = 量子信息
nav-tutorial-modern-optics = 现代光学
nav-tutorial-frontier-facilities = 前沿平台
nav-tutorial-general-applied-physics = 通识与应用
nav-tutorial-quantum-foundations = 量子基础
nav-tutorial-large-facilities-experiments = 大型装置基础物理
nav-tutorial-single-photon-magneto-optics = 单光子与磁光
nav-tutorial-noise-lockin-quantum-control = 噪声与量子控制
nav-tutorial-condensed-ultrasound-laser = 凝聚态与激光
nav-tutorial-forum-tabletop = 论坛桌面实验
nav-tutorial-forum-measurement = 论坛测量实践
nav-tutorial-cross-forum-practicals = 跨论坛电子/化学/天文
nav-tutorial-cross-forum-physics = 跨论坛物理测量

kin-tag = / 经典实验 · 力学
kin-title = 运动学与动力学：伽利略斜面、阿特伍德机与气垫导轨
kin-desc = 用 MPS 刚体世界复现三个课本实验：斜面上的匀加速运动、定滑轮两端的质量差，以及低摩擦导轨上的动量守恒。每节给出解析预期、引擎读数与代码。
kin-s1-title = 1 · 伽利略斜面
kin-s1-p1 = 把 0.25 m 的无摩擦球放在倾角 θ 的斜面上释放，在 1、2、3 s 读取沿斜面的位移。引擎用一块固定的旋转长方体斜面和一个动态球；摩擦为 0，所以球是滑动而不是滚动，加速度是 g sinθ，而不是滚动球的 (5/7)g sinθ。
kin-s1-p2 = θ = 10°、g = 9.81 m/s² 时，a = 1.7034 m/s²，位移为 0.852、3.407、7.666 m，比例 1:4:9。示例用 dt = 1/1000 s 测得 0.852、3.407、7.666 m；残差在毫米量级，来自数值步长，不是几何。阻尼为 0 时，球离开斜面后速度不变，这就是实验的惯性部分。
kin-s2-title = 2 · 阿特伍德机
kin-s2-p1 = 质量 m1、m2 用轻绳跨过理想定滑轮，理论加速度 a = g (m1 − m2)/(m1 + m2)。MPS 没有无质量滑轮约束，因此本实验把系统约化为总质量 M = m1 + m2 受到净驱动力 (m1 − m2)g 的一维问题；刚体世界积分的正是这条约化方程。取 m1 = 0.6 kg、m2 = 0.4 kg，M = 1 kg，驱动力 1.962 N，a = 1.962 m/s²。
kin-s2-p2 = 实测：刚体质量 1.000 kg，1 s 后 a = 1.9620 m/s²，位移 0.9812 m。循环每一步都重新施加力，因为 mps-core 在每步结束清空线性力；torque 会保留到显式清零。这是引擎约定，不是优化。
kin-s3-title = 3 · 气垫导轨
kin-s3-p1 = 气垫导轨让摩擦可以忽略，从而单独考察惯性与动量。两个 1 kg 滑块，左边以 1 m/s 撞向静止的右边，恢复系数为 1。
kin-s3-p2 = 16 次求解迭代、dt = 1/2000 s 时，引擎返回 v1 = 0.012、v2 = 0.988 m/s，总动量 1.000 kg·m/s。1.2% 的残差来自接触求解的速度交换，动量仍然守恒。减小 dt 或提高迭代可以降低残差。
kin-s4-title = 4 · 完整程序
kin-s4-p1 = 下面是完整的 C 程序；JNI 版本使用生成的 MPSNative 类，Rust 版本直接调用 mps_core。一次运行按顺序打印三个读数。同一场景就是可运行的 crates/mps-test/examples/classic_lab_dump.rs。
kin-s4-p2 = 用 cargo run --release -p mps-test --example classic_lab_dump --features core 运行。这个二进制还包含后续章节使用的单摆、转动、碰撞、摩擦、杨氏模量、卡文迪许与公式校验。
kin-s5-title = 5 · 模型的边界
kin-s5-p1 = 这里没有建模的部分：阿特伍德机的滑轮与绳被约化为净驱动力，而不是绕轮的链；气垫导轨没有气膜；斜面是理想固定刚体。滚动球是另一个实验：贴着斜面无滑动滚动的球有 a = (5/7)g sinθ，因为转动惯量吸收了一部分下落能量。要验证纯滑动规律，请用长方体或把摩擦设为 0。

grav-tag = / 经典实验 · 引力
grav-title = 万有引力与天体力学：卡文迪许扭秤与开普勒定律
grav-desc = 用扭秤的扭转角反推出 G，并把行星轨道观测化为三条定律：相等的 T²/a³、六个轨道根数，以及推进它们的 cosmos 世界。
grav-s1-title = 1 · 卡文迪许：称量地球
grav-s1-p1 = 扭秤测量两个小质量球在臂长 L 上受到的力矩 2 G M m L / d²。平衡时 θ = τ/κ，因此 G = κ θ d²/(2 M m L)。引擎把横杆建模为旋转关节上的刚体；关节的力控位置电机（刚度 κ）就是扭丝。引力按几何关系算出的力矩施加，运行结束后读回稳定角度——这正是卡文迪许做的逆过程：他测的是 θ 和 κ，不是 G。
grav-s1-p2 = 取 M = 158 kg、m = 0.73 kg、d = 0.23 m、L = 0.1 m、κ = 1e-5 N·m/rad、阻尼 2e-5，平衡角 θ = 2.91045e-3 rad，反推 G = 6.67430e-11，与输入 6.67430e-11 一致。0.2 × 0.005 × 0.005 m、密度 1000 kg/m³ 的横杆 I_y = 1.6677e-5 kg·m²，大约 30 s 稳定。world_set_newton_gravity_law 可用于成对自引力，但实验室尺度的力矩直接施加，因为引力几何才是受控量。
grav-s2-title = 2 · 从轨道数据归纳开普勒定律
grav-s2-p1 = 开普勒第三定律是 T² = 4π²a³/(GM)，即 T²/a³ = 4π²/(GM)。对地球 GM，a = 7.0e6、1.0e7、3.0e7 m 给出 T = 5828.5、16485.5、46628.1 s，三个商都是 9.904258e-14 s²/m³。公式层分别以 C 的 space_kepler_period、JNI 的 spaceKeplerPeriod、Rust 的 kepler_period 提供。
grav-s2-p2 = 第一、第二定律是对状态矢量的约化：keplerian_elements 返回 (a, e, i, RAAN, argp, 真近点角)，而比角动量 r × v 在二体轨道上保持不变。下面的片段把一个 7000 km 的圆轨道状态矢量化成六个根数；同一个轨道的引擎侧就是卫星与三体章节里讲的 cosmos 中心天体世界。
grav-s3-title = 3 · 完整程序
grav-s3-p1 = 下面的 C、JNI、Rust 程序先跑扭秤，再算三个开普勒周期。运行后打印 θ 与反推的 G，然后每个半长轴一行。
grav-s3-p2 = 卡文迪许需要模拟 30 s，因为扭丝故意做得很软；电机通过运行时入口安装（基于力），而只在构建器里设置的电机默认基于加速度模型。
grav-s4-title = 4 · 建模与未建模
grav-s4-p1 = 引擎不积分扭秤的静电与热漂移，也不考虑源质量的有限尺寸；横杆是单个刚体，引力是单个力矩。要在实验室尺度模拟真实的两体吸引，请用牛顿引力定律并放大 G 或质量。真正的行星用 cosmos 中心天体世界；本页是把它的状态矢量化为三条观测定律的约化步骤。

osc-tag = / 经典实验 · 振动
osc-title = 振动与波动：单摆、耦合摆与梅尔德弦
osc-desc = 用 2π√(L/g) 校验单摆周期，观察能量在两个耦合摆之间的传递，并把受驱动的弦化成一排驻波频率。
osc-s1-title = 1 · 单摆
osc-s1-p1 = 1 m、1 kg 的摆球用绳关节挂在支点上，从 5° 释放。绳关节只约束支点到摆球的距离，不附加弯曲约束，这正是单摆模型。x 的连续两次过零相隔半个周期；引擎测得 T = 2.0080 s，小角度公式为 2.0061 s（偏高 0.09%）。
osc-s1-p2 = 绳关节是最大距离约束：可以松弛，但不能伸长。周期与摆球质量无关，因此密度只决定读出的尺度；5° 释放让振幅修正（约 0.05%）小于求解器差异。
osc-s2-title = 2 · 耦合摆与共振
osc-s2-p1 = 两个相同的 1 m、1 kg 摆相距 0.5 m，用静止长度 0.5 m、刚度 1 N/m 的弹簧连接。两个简正模式是 ω0 = √(g/L) 与 ωd = √(g/L + 2k/m)，拍频周期 2π/(ωd − ω0) = 20.64 s。引擎把左摆的 5° 释放传递到右摆：t = 10 s 时右摆振幅 0.0858 m（初始 0.0872 m），左摆只剩 0.0009 m。
osc-s2-p2 = 两个摆球都锁住转动，使耦合弹簧的局部 X 轴始终与世界 X 对齐；弹簧关节本身基于力，因此 1 N/m 就是每米 1 牛顿。不锁转动时，弹簧轴会随摆球旋转，测得的拍频会漂移。程序中 2.5、5、7.5、10、12 s 的采样展示这次交换。
osc-s3-title = 3 · 梅尔德弦
osc-s3-p1 = 弦的张力为 T、线密度为 μ 时，波速 v = √(T/μ)，驻波模式 f_n = n v/(2L)。T = 10 N、μ = 0.02 kg/m、L = 1.2 m 时：v = 22.36 m/s，f1 = 9.317 Hz，λ1 = 2.40 m。
osc-s3-p2 = MPS 的弦是 `soft_rope_create` 创建的 XPBD 粒子链；ABI 发布的是应变（当前长度减静止长度再除以静止长度），不是以牛顿为单位的张力。要做张紧的弦，就固定一端、在另一端加载或驱动，并读回应变；绳索章节详细讲了这条读回路径。片段给出绳索描述符与应力读取。
osc-s4-title = 4 · 完整程序
osc-s4-p1 = 下面的程序跑单摆与耦合摆，并打印梅尔德共振数。单摆的过零按步长展开；耦合摆只在拍频时刻采样。
osc-s4-p2 = 固定 dt 时结果是确定的。单摆的 0.09% 差异与耦合摆的振幅都来自半隐式欧拉积分，不是拟合。
osc-s5-title = 5 · 边界
osc-s5-p1 = 绳关节是无质量的定距约束，不是有质量的纤维；弹簧关节没有扭转项；梅尔德弦是另一个模型（XPBD 粒子链），应变读回只是张力的替代量。小角度周期是首项；大角度单摆应与椭圆积分给出的周期比较，而不是这个公式。

rot-tag = / 经典实验 · 转动
rot-title = 刚体转动：转动惯量与陀螺进动
rot-desc = 用已知扭矩测角加速度反推出转动惯量，再让质心偏置的圆盘自转，把进动与 mgd/(Ix ω) 比较。
rot-s1-title = 1 · 测量转动惯量
rot-s1-p1 = 1 kg、0.1 × 0.2 × 0.04 m 的方块受到绕竖直轴的 0.01 N·m 扭矩。长方体 Iy = m(a² + c²)/12 = 9.666667e-4 kg·m²，所以 α = τ/I = 10.3448 rad/s²。1 s 后测得角速度 10.3448 rad/s，I = τ/ω = 9.666667e-4 kg·m²，与理论完全一致。
rot-s1-p2 = 方块不受重力，也没有阻尼。mps-core 中 `rigid_body_add_torque` 加入的扭矩会跨步保留，而线性力每步结束会被清空；因此扭矩只加一次是对的。加阻尼会让线性上升变成指数趋近，破坏 I = τ/ω 的读法。
rot-s2-title = 2 · 陀螺进动
rot-s2-p1 = 对称圆盘绕自转轴的 Ix = 0.0025 kg·m²，质量 0.5 kg，质心距球形支点 0.2 m。重力给出 τ = m g d = 0.981 N·m；自转 ω_s = 200 rad/s 时，稳态进动角速度 Ω = m g d/(Ix ω_s) = 1.962 rad/s。
rot-s2-p2 = 在 1.0–1.5 s 区间测得自转轴方位角速率为 1.9496 rad/s（偏低 0.6%），倾角从 -0.046 变到 -0.089 rad；章动是一个小瞬态。请从旋转四元数读局部 X 轴的方位角，而不是读角速度的 y 分量：即使是稳态进动，后者也会随自转振荡。
rot-s2-p3 = 无碰撞体的动态刚体要到第一步才取得额外质量属性；代码先跑一步零自转的 `world_step`，再调用 `rigid_body_set_angvel`。如果在构建器里就设置自转，第一步的质量为零会让自转被耗掉。
rot-s3-title = 3 · 完整程序
rot-s3-p1 = 下面的程序依次跑转动惯量方块与陀螺。陀螺以 dt = 1e-5 s 跑 1.5 s；自转在第一步之后设置。
rot-s3-p2 = 运行无界面且确定。这个步长下 0.6% 的进动偏差来自积分瞬态与残余章动；闭式值是目标。
rot-s4-title = 4 · 边界
rot-s4-p1 = 圆盘的惯量以额外质量属性传入，而不是从网格推导；球形关节允许自由转动，但只在其锚点约束平移。转动惯量实验用解析 I 已知的长方体；对复合体或软体，要从各部件组装惯量，并在无重力、无阻尼的运行里读回。

coll-tag = / 经典实验 · 动量
coll-title = 碰撞与动量：牛顿摆与弹性/非弹性碰撞
coll-desc = 五个球展示弹性链的一端弹出，两个球用来核对恢复系数 1 与 0 时的动量与能量。
coll-s1-title = 1 · 牛顿摆
coll-s1-p1 = 五个 0.1 m 的球，相邻间隙 2 mm，第六个球以 1 m/s 入射。等质量、恢复系数 1 使每一对交换速度；波传过去后最右端球以 1.000 m/s 离开，入射球停下。
coll-s1-p2 = 完全贴紧的球构成同时多接触，顺序求解器会把它解成分散的推挤：同一段代码把间隙改成 0 后测得 0.017、0.204、0.308、0.371、0.433 m/s。2 mm 间隙让接触依次发生，恢复课本里的一端弹出结果。这是碰撞布置的细节，不是恢复系数设置。运行使用 16 次求解迭代、dt = 1/2000 s、无重力。
coll-s2-title = 2 · 弹性与非弹性对撞
coll-s2-p1 = 两个 4.19 kg 的球以 1 m/s 对撞。恢复系数 1 时速度交换（0 与 1 m/s），动能保持 2.094 J。恢复系数 0 时两球都以 0.5 m/s 离开；动量保持 4.189 kg·m/s，动能减半为 1.047 J。
coll-s2-p2 = 引擎通过 `rigid_body_get_linvel_out` 读速度、`rigid_body_get_mass` 读质量。实测为 0.000 / 1.000 与 0.500 / 0.500 m/s，两次运行的动量都是 4.189 kg·m/s。
coll-s3-title = 3 · 完整程序
coll-s3-p1 = 下面的 C、JNI、Rust 程序共用一个球辅助函数：半径 0.1 m、密度 1000 的动态球质量为 4.18879 kg，摩擦为 0，gravity_scale 为 0。先建牛顿摆，再跑两个恢复系数。
coll-s3-p2 = 动量与能量的打印都来自逐刚体的质量与速度读回，没有把解析速度写进输出。
coll-s4-title = 4 · 边界
coll-s4-p1 = 接触求解器是序列冲量求解器，不是事件驱动的硬球链；完全同时的冲击不在它的模型里。本页每次运行摩擦都为 0；真实的牛顿摆球会滚动，并通过摩擦和声音损失一点能量。非弹性对撞后两球保持接触，因此共同的 0.5 m/s 是撞后平衡，不是粘合约束。

hydro-tag = / 经典实验 · 流体
hydro-title = 流体力学：托里拆利水银柱、文丘里管与雷诺转变
hydro-desc = 三个给流体课程定锚的闭式实验：水银柱测大气压、收缩管测压降，以及层流到湍流的临界转变。
hydro-s1-title = 1 · 托里拆利水银柱
hydro-s1-p1 = 水银柱平衡大气压：p = ρgh，所以 h = p/(ρg)。取 p = 101325 Pa、ρ = 13546 kg/m³（0 °C 的水银）、g = 9.80665 m/s²，得 h = 0.7628 m，即 762.8 mmHg。
hydro-s1-p2 = 课本的 760 mmHg 用 ρ = 13595.1 kg/m³ 和标准大气压；2.8 mm 的差来自密度取值，不是数值误差。刚体世界不建模密封水银柱；这是静水公式，流体章节的 SPH 路径才是自由液面的模拟入口。
hydro-s2-title = 2 · 伯努利与文丘里管
hydro-s2-p1 = 连续性给 A1v1 = A2v2，伯努利在等高时给 p1 + ½ρv1² = p2 + ½ρv2²。4:1 的收缩、入口 v1 = 2 m/s 得 v2 = 8 m/s，水密度 1000 kg/m³ 时 p1 − p2 = 30000 Pa。
hydro-s2-p2 = Rust 里压强关系是 `mps_formula::fluid::bernoulli_pressure_checked`；C 与 JNI 帧在本地重复同一套代数，因为这些公式入口不在 C/JNI 面上。动能项是 ½ρv²，不是 ρv²；文丘里压降随速度平方增长。
hydro-s3-title = 3 · 雷诺实验
hydro-s3-p1 = Re = ρvD/μ。水密度 1000 kg/m³、1 m/s、50 mm 管、μ = 1e-3 Pa·s 时 Re = 50000，远高于 4000 的湍流阈值。Re = 2300 对应的临界速度是 vc = Re_c μ/(ρD) = 0.0460 m/s。
hydro-s3-p2 = 公式层的 `flow_regime` 返回 0 层流、1 过渡、2 湍流；Rust 运行打印 2。引擎的空气阻力定律在自己的力模型里使用 Re，但管流实验属于公式层测量；流体章节的 SPH 管线是粒子层的对应物。
hydro-s4-title = 4 · 完整程序
hydro-s4-p1 = 程序按顺序打印三个数。Rust 调用公式函数；C 与 JNI 重复闭式，因为这三条恒等式并未全部作为 C 符号导出。
hydro-s4-p2 = 单位很重要：水银密度用 kg/m³，压强用 Pa，g 用 m/s²。把 13.6 g/cm³ 或 760 mmHg 当输入会改变末位数字。
hydro-s5-title = 5 · 边界
hydro-s5-p1 = 这些是稳态、不可压、单相、单点的测量。它们不建模速度剖面、入口损失、弯月面或湍流谱；SPH 流体路径可以显示流动，但它的标定是另一项工作。

mat-tag = / 经典实验 · 材料
mat-title = 摩擦与材料力学：斜面摩擦与杨氏模量
mat-desc = 斜面区分静摩擦与动摩擦，受载钢丝则从伸长量反推出弹性模量。
mat-s1-title = 1 · 斜面上的静摩擦与动摩擦
mat-s1-p1 = 1 kg 滑块放在静摩擦系数 0.5、动摩擦系数 0.4 的斜面上。20° 时 tanθ = 0.364 < 0.5，保持静止；30° 时 tanθ = 0.577 > 0.5，开始滑动，a = g(sinθ − 0.4cosθ) = 1.507 m/s²，s(1 s) = 0.7534 m。
mat-s1-p2 = 引擎的库仑定律是接触钩子：读切向相对速度，低于 0.01 m/s 阈值用静摩擦系数，高于它用动摩擦系数。1 s 后实测：20° 位移 0.0002 m（保持静止），30° 位移 0.7385 m（理论 0.7534 m）；2% 的不足来自静动转换与求解器。定律启用时覆盖碰撞体自带的摩擦。
mat-s2-title = 2 · 用伸长量测杨氏模量
mat-s2-p1 = 长 L0 = 2 m、面积 A = 1e-6 m²、模量 E = 200 GPa 的钢丝，轴向刚度 k = EA/L0 = 1e5 N/m。挂 10 kg 后 mg = 98.1 N，伸长 mg/k = 9.810e-4 m；由应力/应变反推 E = 2.000e11 Pa。
mat-s2-p2 = 引擎模型是静止长度 2 m、刚度 1e5 N/m、阻尼 200 N·s/m 的力控弹簧关节。两个刚体都绕 z 旋转 -90°，使弹簧局部 X 轴就是钢丝方向；重物刚体锁住转动并携带 10 kg 额外质量。1 s 后实测伸长 9.8099e-4 m。弹簧关节的刚度以 N/m 计，是因为它的模型基于力（`SpringJointBuilder::new` 正是这样设置）。
mat-s3-title = 3 · 完整程序
mat-s3-p1 = 下面的 C、JNI、Rust 程序先把库仑定律用于两个坡角，再挂钢丝。两个摩擦运行各用独立世界，均取 8 次求解迭代、dt = 1/1000 s；杨氏模量运行取 dt = 1/2000 s。
mat-s3-p2 = 材料公式层还提供 `hookes_law_uniaxial`、`stress_from_strain` 与 `shear_modulus`，它们是点计算。引擎的弹簧路径是空间版本，其刚度是乘积 EA/L0，不是 E 本身。
mat-s4-title = 4 · 边界
mat-s4-p1 = 斜面是理想刚性坡；库仑钩子只给接触一个摩擦系数，不模拟微凸体或粘滑。钢丝是弹簧关节，因此质量集中在重物上、应变均匀；分布式的杆需要软体或粒子链。超出这个弹性范围之后，应力、屈服和疲劳应使用公式层的本构关系。

arot-tag = / 经典实验 · 高级转动
arot-title = 高级转动：三线摆、陀螺进动与章动、中间轴定理
arot-desc = 三线摆测转动惯量并检验平行轴定理；陀螺把进动频率与自转频率联系起来并展示自由章动；抛书展示不稳定中间轴。
arot-s1-title = 1 · 三线摆
arot-s1-p1 = 三线摆用三根长 L 的线在半径 R 处悬挂平台。小扭转下的恢复力矩常数 κ = m g R²/L，因此周期 T = 2π√(I/κ) 给出 I = m g R² T²/(4π² L)。引擎把悬吊建模为旋转关节，力控位置电机的刚度就是 κ；平台是 0.4 × 0.02 × 0.4 m、1.6 kg 的平板，另加 0.5 kg 点质量，偏移 d。
arot-s1-p2 = d = 0.05 m 时周期 1.9340 s、I = 4.391613e-2 kg·m²；d = 0.15 m 时 2.1430 s、5.392069e-2 kg·m²。差值 1.000456e-2 kg·m²，平行轴预测 m d² = 0.010000 kg·m²（偏高 0.046%）。总悬吊质量 2.1 kg；附加质量通过引擎的额外质量属性与平台合并，因此偏移贡献由引擎计算，而不是写进平台的碰撞体。
arot-s2-title = 2 · 陀螺进动与章动
arot-s2-p1 = 质心偏移 d 的对称陀螺由重力给出 τ = m g d，稳态进动率 Ω = m g d/(I_x ω_s)，I_x 为自转惯量。0.5 kg 圆盘、d = 0.2 m、I_x = 2.5e-3 kg·m²，自转 200、800、1600 rad/s 时，实测进动率 1.9720、0.4900、0.2454 rad/s，理论 1.9620、0.4905、0.2453 rad/s。
arot-s2-p2 = 章动在无力矩对称陀螺上观察：绕 x 自转 200 rad/s，另加 20 rad/s 横向分量。对称轴绕常角动量进动，频率 L/I_transverse = 400.5 rad/s；实测 400.7 rad/s，最大倾角 0.1004 rad，理论 2 atan(0.025/0.5) = 0.0999 rad。请从旋转四元数读自转轴方位角，不要读角速度的 y 分量。
arot-s3-title = 3 · 中间轴定理
arot-s3-p1 = 长方体有三个主惯量，中间那个不稳定。0.3 × 0.2 × 0.1 m 的盒子分别绕 x、y、z 以 5 rad/s 自转，另两轴加 1e-3 rad/s 扰动，无力矩积分 10 s。绕 x 与 z 时自转轴回到初始方向（终态点积 1.0000）；绕 y 时翻转（终态点积 -1.0000）。
arot-s3-p2 = 代码取出旋转四元数中的自转轴方向，再与初始轴比较。每次运行的角动量都守恒，变化的是刚体姿态。这就是抛书绕中间轴旋转时看到的失稳。
arot-s4-title = 4 · 完整程序
arot-s4-p1 = 下面的完整程序用 C、JNI、Rust 跑三个实验。三线摆、陀螺和盒子各自使用独立世界；陀螺遍历三个自转频率，并跑一次无力矩章动。同一场景在 crates/mps-test/examples/classic_lab_advanced_dump.rs。
arot-s4-p2 = 固定 dt 时结果确定。三线摆 0.046% 的平行轴偏差与陀螺进动残差都是积分的残差，不是拟合参数。
arot-s5-title = 5 · 边界
arot-s5-p1 = 三线摆是单个扭转弹簧；线质量、平台倾斜与小角度近似都不在模型内。陀螺是球形支点的对称陀螺；自由章动运行按构造去掉了重力与关节。盒子是单个刚性长方体，没有空气阻力、接触或变形。中间轴定理说的是主轴，非主轴自转会出现不同运动。

flab-tag = / 经典实验 · 流体实验
flab-title = 流体实验：皮托、雷诺、水头损失与射流动量
flab-desc = 把伯努利与雷诺关系变成四个测量值：滞止压强、转捩速度、管道水头损失与射流反力。
flab-s1-title = 1 · 伯努利与皮托管
flab-s1-p1 = 皮托管测滞止压强 p0 = p + ½ρv²，所以动压 q = ½ρv²。空气密度 1.225 kg/m³、30 m/s 时 q = 551.25 Pa；水 2 m/s 时 q = 2000 Pa。4:1 收缩的文丘里管、入口 2 m/s 时 v2 = 8 m/s，水中压降 30000 Pa。
flab-s1-p2 = 皮托与文丘里是同一个伯努利关系：皮托把气流引向滞止点，文丘里测两个截面的静压差。C 帧里的 `fluid_bernoulli_pressure` 由总压返回静压；Rust 帧调用 `bernoulli_pressure_checked`。刚体世界不求解流动；公式层与流体章节的 SPH 管线是两条路径。
flab-s2-title = 2 · 雷诺与转捩
flab-s2-p1 = Re = ρvD/μ。水密度 1000 kg/m³、1 m/s、50 mm 管、μ = 1e-3 Pa·s 时 Re = 50000，远高于 4000 的湍流阈值。Re = 2300 对应的临界速度 vc = Re_c μ/(ρD) = 0.0460 m/s。
flab-s2-p2 = 公式层的 `flow_regime` 返回 0、1、2 分别对应层流、过渡、湍流；程序打印 2。引擎的空气阻力定律在自己的力模型里使用 Re，但管流实验属于公式层结果；流体章节的 SPH 管线是粒子层对应物。
flab-s3-title = 3 · 沿程与局部水头损失
flab-s3-p1 = 达西-魏斯巴赫给 h_f = f(L/D)v²/(2g)，管件给 h_m = Kv²/(2g)。Re = 50000、相对粗糙度 1e-4 时，Colebrook 因子 f = 0.02125。L = 10 m、D = 0.05 m、v = 1 m/s 时 h_f = 0.2166 m；K_total = 5.4（入口 0.5、弯头 0.9、阀门 4.0）时 h_m = 0.2752 m，总压降 4825 Pa。
flab-s3-p2 = C 与 JNI 帧运行同一个 30 次 Colebrook 迭代；Rust 帧调用 `darcy_friction_factor`。局部损失系数 K 是管件的属性，不是普适常数；这里的 5.4 是三个具名管件之和。
flab-s4-title = 4 · 射流动量
flab-s4-p1 = 面积 A、速度 v 的自由射流，m_dot = ρAv。平板把射流转向 90° 时受力 F = ρAv²；180° 回流叶片受力加倍，因为动量变化翻倍。10 mm 射流、10 m/s 的水给出 m_dot = 0.7854 kg/s，F_flat = 7.854 N，F_180 = 15.708 N。
flab-s4-p2 = 这是控制体动量定理：F = m_dot(v_in − v_out) 加上压力项。自由射流的压力项可忽略；引擎的粒子/流体路径可以产生射流，但本实验的反力是公式层结果。
flab-s5-title = 5 · 完整程序
flab-s5-p1 = 程序按顺序打印皮托、文丘里、管道与射流读数。C 帧使用 `fluid_bernoulli_pressure`；JNI 帧重复闭式，因为这些入口不在 JNI 面上。同样的计算在 crates/mps-test/examples/classic_lab_advanced_dump.rs。
flab-s5-p2 = 单位是 kg/m³、m/s、Pa 与米。相对粗糙度无量纲（ε/D）；把绝对粗糙度（米）直接代入会改变摩擦因子。
flab-s6-title = 6 · 边界
flab-s6-p1 = 这些是稳态、不可压、单相、单点的测量。它们不建模速度剖面、入口段、弯月面或湍流谱；SPH 路径可以可视化流动，但它的标定是另一项练习。

amat-tag = / 经典实验 · 高级材料
amat-title = 高级材料：拉伸与压缩、扭转试验、弯扭组合
amat-desc = 钢与铸铁的弹性应力-应变点，用关节扭转弹簧测量的圆轴扭转，以及弯扭组合下的主应力状态。
amat-s1-title = 1 · 拉伸与压缩
amat-s1-p1 = 弹性范围内 σ = Eε。低碳钢 E = 200 GPa，屈服 250 MPa 对应 ε = 1.25e-3，强度极限 400 MPa 对应大得多的塑性应变；铸铁是脆性的：150 MPa 拉伸在 8.82e-4 断裂，600 MPa 压缩到 3.53e-3。400 MPa 与 600 MPa 是强度值，不是弹性点；公式层的 hookes_law_uniaxial 只返回弹性应变，所以这里不建模塑性段。
amat-s1-p2 = 弹性段的引擎侧就是上一章的弹簧关节：它从伸长量反推 E。完整曲线方面，材料层有屈服判据（von_mises_yield_check、tresca_yield_check）以及断裂/疲劳公式，但没有弹塑性应力-应变本构；本页说明这个边界，而不是画一条引擎算不出的塑性曲线。
amat-s2-title = 2 · 扭转试验
amat-s2-p1 = 实心圆轴直径 D、长度 L：极惯性矩 J = πD⁴/32，切变模量 G = E/(2(1+ν))，扭转角 φ = T L/(GJ)，最大切应力 τ = T(D/2)/J。钢 E = 200 GPa、ν = 0.3 时 G = 76.923 GPa；D = 0.02 m、L = 1 m、T = 100 N·m 时 J = 1.5708e-8 m⁴，K = GJ/L = 1208.3 N·m/rad，φ = 0.08276 rad，τ = 63.7 MPa。
amat-s2-p2 = 引擎模型是旋转关节，力控位置电机的刚度是 K；圆轴用 8 kg 方块代替。100 N·m 扭矩测得的扭转角为 0.08276 rad，(T/φ)L/J 反推 G = 7.6923e10 Pa。电机的 max_force 必须大于 T：代码用 1e6 N·m；如果限制到 1 N·m，轴会一直转、无法平衡。关节是集总弹簧；真实圆轴的扭转沿 L 线性分布，但均匀轴端部总转角仍是 T L/(GJ)。
amat-s3-title = 3 · 弯扭组合
amat-s3-p1 = 直径 D 的圆轴承受弯矩 M 与扭矩 T 时，σ = M(D/2)/I，I = πD⁴/64；τ = T(D/2)/J，J = 2I。D = 0.04 m、M = 200 N·m、T = 100 N·m 时：σ = 31.83 MPa，τ = 7.958 MPa。主应力为 (σ/2) ± √((σ/2)² + τ²) = 33.71 MPa 与 -1.879 MPa；von Mises 应力 √(σ² + 3τ²) = 34.69 MPa。
amat-s3-p2 = C 与 JNI 帧调用 material_mechanics_principal_stresses 与 material_mechanics_von_mises_stress；Rust 帧使用对应的 mps_formula 函数。引擎的刚体求解器积分运动，不计算截面应力；轴的应力状态属于公式层计算。
amat-s4-title = 4 · 完整程序
amat-s4-p1 = 程序打印钢/铸铁弹性点、扭转常数与引擎扭转角，以及弯扭组合的主应力与 von Mises 应力。扭转世界取 dt = 1/2000 s、6000 步；其余量都是点计算。同一场景在 crates/mps-test/examples/classic_lab_advanced_dump.rs。
amat-s4-p2 = C 与 JNI 帧用出参调用材料力学入口；Rust 帧直接调用函数。打印转换为 MPa 之前，所有值都是 SI 单位。
amat-s5-title = 5 · 边界
amat-s5-p1 = 弹性段是线性的；屈服、强度极限与断裂只作为数值比较，不模拟材料演化。扭转关节只有一个集总刚度与一个惯量；不建模切应力分布、翘曲或空心轴（J 会不同）。弯扭组合用外表面最大应力；应力集中、残余应力与循环载荷不在本页。

vib-tag = / 经典实验 · 振动、波与声学
vib-title = 振动、波与声学：共振、驻波、李萨如图形与凯特摆
vib-desc = 变频驱动下的阻尼振子、弦与环的驻波、两个垂直振动合成的李萨如图形，以及测量 g 的可逆摆。
vib-s1-title = 1 · 受迫振动与共振
vib-s1-p1 = 1 kg 滑块在无摩擦导轨上受 F0 sin(ωt) 驱动，F0 = 0.1 N，固有频率 1 Hz，阻尼比 ζ=0.1。稳态振幅 A = F0/√((k−mω²)²+(cω)²)。引擎通过移动关节施加外力，力控电机就是弹簧和阻尼；实测与理论振幅在 0.5% 内一致。
vib-s1-p2 = f/f0 = 0.5、1.0、2.0 时实测振幅 0.003348、0.012615、0.000838 m，理论 0.003348、0.012665、0.000837 m。1.0 处略低来自有限阻尼；峰值在 0.99 f0 附近。阻尼比另在工程章节测量（ζ = 0.1004）。
vib-s2-title = 2 · 弦驻波与环形驻波
vib-s2-p1 = 固定端弦：v = √(T/μ)，f_n = n v/(2L)，λ_n = 2L/n。可运行示例把弦做成 30 段弹簧，张力 4 N、线密度 0.1 kg/m；实测 f1 = 2.6357、f2 = 5.2731、f3 = 7.9164 Hz，反推 v = 6.3258、6.3278、6.3331 m/s，理论 6.3246 m/s。
vib-s2-p2 = 环的边界条件是周期性的，所以波长必须整除周长：λ_n = L/n，f_n = n v/L。n=1 是刚性倾斜，第一个弹性模式是 n=2。同一张力与密度下，32 个质点的环给出 f2 = 12.5913 Hz、f3 = 18.7758 Hz，理论 12.6498、18.9747 Hz；x-y 平面内的径向导向力保持半径，但不增加线性 z 刚度。
vib-s3-title = 3 · 李萨如图形
vib-s3-p1 = 两个垂直振子频率 2 Hz 与 3 Hz、相位差 90° 时描绘李萨如图形。公式 x = A cos(ω_x t)、y = A cos(ω_y t+φ) 在公共周期 T = 1 s 闭合；2:3、φ=π/2 时回到 (A,0)，引擎闭合误差 9.8e-5。2:4 是 8 字形；2:2、φ=π/2 是半径 A 的圆。
vib-s3-p2 = 下面的程序计算解析的李萨如检查（闭合、半径）与弦/环公式。积分两个移动关节振子和 30 段弦的引擎版本在可运行示例中，并打印实测频率与闭合误差。
vib-s4-title = 4 · 凯特可逆摆
vib-s4-p1 = 1 m、1 kg 的均匀杆，刀口在 h1 = 0.2 m 与 h2 = 0.416833 m，满足 h1h2 = I_cm/m = (ℓ²+t²)/12，两个周期相等。2° 释放时引擎给出 T1 = T2 = 1.5760 s。凯特关系 g = 4π²L/T²，L = h1+h2 = 0.6168 m，反推 9.8043 m/s²，比 9.81 低 0.06%。
vib-s4-p2 = 等周期条件是 h1h2 = I_cm/m，而不是随便取两个对称刀口：对称刀口也有相等周期，但仅在 h² = I_cm/m 时刀口间距才等于等效单摆长度。2° 释放让大角度修正低于 0.02%。
vib-s5-title = 5 · 完整程序
vib-s5-p1 = 下面的程序用 C、JNI、Rust 运行受迫振子、凯特摆与公式检查。引擎弦/环链和双振子李萨如版本在 crates/mps-test/examples/classic_lab_third_dump.rs。
vib-s5-p2 = 弦链用 30 段弹簧，静止长度 0.039 m；环用 32 个质量点和无 z 分量的径向导向力。受迫振子取 15 s 运行的最后 4 s 最大 |x| 作为稳态振幅。
vib-s6-title = 6 · 边界
vib-s6-p1 = 受迫振子是线性单模；弹簧关节是集总元件，因此不含线质量与分布模式。弦链刚度高（4000 N/m），能分辨纵向模式；环的导向力是模型支撑，不是真实框架。凯特摆的杆是均匀长方体；刀口是理想铰，无摩擦。李萨如用两轴等幅；不等幅或非整数比需要一般双频形式。

eng-tag = / 经典实验 · 工程力学
eng-title = 工程力学：轴承摩擦、球磨机与阻尼
eng-desc = 飞轮在随转速变化的轴承力矩下衰减，旋转球磨机的临界转速与脱落角来自质点平衡，自由衰减给出阻尼比。
eng-s1-title = 1 · 轴承摩擦阻力矩
eng-s1-p1 = 5 kg、半径 0.2 m 的飞轮装在竖直旋转关节上，初始 20 rad/s。轴承摩擦建模为 τ = τ0 + bω，τ0 = 0.5 N·m、b = 0.02 N·m·s/rad。引擎每步施加反向力矩，每 0.25 s 采样 ω，并把 I(ω_i−ω_{i+1})/dt 对平均转速拟合。
eng-s1-p2 = 拟合得到 τ0 = 0.4999 N·m、b = 0.0200 N·m·s/rad。飞轮惯量 I = 0.1 kg·m²；该模型的停止时间 (I/b) ln(1 + bω0/τ0) = 2.94 s。
eng-s2-title = 2 · 球磨机工作过程
eng-s2-p1 = 在标准质点球磨机模型中，小球被约束在半径 r 处；从底部量起的角 θ 处径向平衡为 N = m(rω² + g cos θ)。N = 0 时离开壁面，从顶部量的脱落角满足 cos α = rω²/g；ω ≥ √(g/r) 时留在顶部。r = 0.23 m 时临界转速 6.5309 rad/s（1.039 rev/s）。
eng-s2-p2 = ω = 3.0、4.5、6.0、6.5 rad/s 时，从顶部量的脱落角为 77.82°、61.66°、32.43°、7.87°。本章采用这个理想模型；带衬板接触的三维滚球属于另一项接触标定练习，滚球并不严格遵循质点临界转速。
eng-s3-title = 3 · 自由衰减测阻尼比
eng-s3-p1 = 把 1 kg 振子从 1 cm 释放并取正峰值。k = 4π² N/m、c = 2ζω_n = 1.257 N·s/m 时，峰值依次为 0.010000、0.005305、0.002814、0.001493、0.000792、0.000420 m。五个周期的对数衰减给出 ζ = 0.1004，理论 0.1000。
eng-s3-p2 = 阻尼比 ζ = δ/√(4π²+δ²)，δ = (1/n)ln(x0/xn)。同一个移动关节电机既给刚度也给阻尼；引擎的阻尼是黏性的，不是库仑的。
eng-s4-title = 4 · 完整程序
eng-s4-p1 = 下面的程序用 C、JNI、Rust 运行飞轮拟合、球磨机角度与自由衰减拟合。球磨机部分是公式层质点模型；另外两项是引擎运行。
eng-s4-p2 = 轴承拟合用 0.25 s 间隔的中心差分；阻尼峰值用速度变号检测，只收集正峰值。
eng-s5-title = 5 · 边界
eng-s5-p1 = 轴承模型对转速线性；干摩擦静摩擦、温度相关黏度和径向载荷没有包含。球磨机模型假设无滑移、单个质点；三维接触路径故意不在本章代码内。阻尼振子是集总质量-弹簧-阻尼器。

evr-tag = / 经典实验 · 生活化力学
evr-title = 生活化力学：麦克斯韦轮、离心管、动量交换、猴与猎人
evr-desc = 四个以刚体为核心的课堂演示：势能转为平动与转动、旋转试管的临界转速、抛接重物的动量守恒，以及下落靶被抛体命中。
evr-s1-title = 1 · 麦克斯韦轮与滚动能量
evr-s1-p1 = 麦克斯韦轮把重力势能转为平动与转动。转动惯量 I、轴半径 r 的轮：mgh = ½mv² + ½Iω²，v = rω；加速度 g/(1 + I/(m r²))。下面的引擎场景是均匀轮沿 20° 斜面滚下：滚动约束 v = Rω 给出同样的能量平衡，并直接检验它。
evr-s1-p2 = 1 kg、半径 0.2 m 的轮（I = 0.02 kg·m²）滚动 1.2 s：v = 2.7005 m/s，Rω = 2.7008 m/s，mgh = 5.4581 J，动能 5.4699 J（高 0.22%），滑移 0.0003 m/s。轴半径 r 的麦克斯韦轮用同一 mgh 关系给出 a = g/(1 + I/(m r²))；细轴使加速度很小。
evr-s2-title = 2 · 离心管
evr-s2-p1 = 竖直旋转轮上半径 r = 0.3 m 的试管：最高点所需向心加速度为 rω²。管对水的法向力 N/m = rω² − g；在 ω_c = √(g/r) = 5.7184 rad/s（0.910 rev/s）变号。
evr-s2-p2 = 4.5、5.5 rad/s 时 N/m = −3.735、−0.735 m/s²：水离开试管；6.5、7.5 rad/s 时 +2.865、+7.065 m/s²：被压住。临界转速处 rω² = g，这就是验证。
evr-s3-title = 3 · 小车上的动量交换
evr-s3-p1 = 50 kg 小车以 4 m/s 抛出 5 kg 重物，同时反冲 v_A = −mv/M_A = −0.4 m/s。60 kg 静止小车接住它；动量守恒给出 v_B = mv/(M_B+m) = 0.3077 m/s。
evr-s3-p2 = 引擎把两辆小车约束在无摩擦 x 轨上；重物以零恢复系数撞上第二辆小车。接住后实测 v_A = −0.400、v_B = v_load = 0.308 m/s，总 x 动量为 −0.0000 kg·m/s。
evr-s4-title = 4 · 猴与猎人
evr-s4-p1 = 位于 (0,0)、速度 (4,2) m/s 的抛体瞄准 (2,1) 的目标，目标同时释放。两者有相同的向下加速度；抛体相对无重力直线的下偏等于目标的下降。
evr-s4-p2 = t = 0.25 s 时两者下降都是 0.3067 m；首次接触在 0.4735 s，与半径和 0.1 m、相对速度 4.472 m/s 一致（理想点目标在 0.5 s 相遇）。
evr-s5-title = 5 · 完整程序
evr-s5-p1 = 下面的程序用 C、JNI、Rust 运行滚轮、离心管公式、小车交换与猴猎命中。这里的麦克斯韦轮是滚轮类比；没有包含真正解绕的绳与可变约束。
evr-s5-p2 = 滚轮用旋转后的圆柱碰撞体；小车用移动关节；猴与猎人用两个受重力的球。
evr-s6-title = 6 · 边界
evr-s6-p1 = 滚轮是刚性斜面上的圆柱，库仑摩擦；没有建模麦克斯韦轮的绳/轴约束与绕绳。离心管是质点水模型；引擎的三维管接触未使用。小车无摩擦、无转动；重物是长方体。猴与猎人是有限半径的球，所以首次接触略早于理想 0.5 s。

mod-tag = / 近代物理 · 量子现象
mod-title = 近代物理：塞曼、弗兰克-赫兹、密立根与光电效应
mod-desc = 四个确立能量、电荷与光量子化的测量：磁场中的光谱分裂、电子非弹性碰撞、油滴电荷台阶与遏止电压斜率。
mod-s1-title = 1 · 塞曼效应
mod-s1-p1 = 磁场把能级分裂为 m_l 分量；正常塞曼效应的能量间隔为 μ_B B，频率间隔 dν = μ_B B/h = 13.996 GHz/T。B = 1 T 时，钠 589.3 nm 线分裂 dλ = λ²dν/c = 0.01621 nm 成为三重线，中央分量不移动。
mod-s1-p2 = 三重线间距与 B 成正比，三个分量对应 m_l = −1,0,+1，是空间量子化的标志。反常塞曼（如钠 D 线）还包含自旋与 g 因子，会出现更多分量；程序打印正常效应分裂。
mod-s2-title = 2 · 弗兰克-赫兹实验
mod-s2-p1 = 电子穿过汞蒸气时可在非弹性碰撞中损失 4.9 eV；加速电压达到 4.9、9.8、14.7 V 时收集极电流出现下陷。第一激发对应 f = 4.9 eV/h = 1.184815e15 Hz，λ = hc/E = 253.0 nm。
mod-s2-p2 = 电压间距是原子能级分立的证明。程序打印下陷序列与激发频率/波长；它是对能级间隔的定量读数，不是第一性原理碰撞蒙特卡洛。
mod-s3-title = 3 · 密立根油滴实验
mod-s3-p1 = 半径 0.5 μm、密度 900 kg/m³ 的油滴，极板间距 5 mm，质量 4/3πr³ρ。平衡 qU/d = mg 给出 U_n = mgd/(ne)；n = 1..5 时平衡电压 144.268、72.134、48.089、36.067、28.854 V。
mod-s3-p2 = 反推 q = mgd/U 得 q/e = 1.000000、2.000000、…、5.000000：电荷以 e 为单位量子化。真实实验用斯托克斯终端速度求半径；这里固定半径以单独展示电荷台阶。
mod-s4-title = 4 · 光电效应与普朗克常量
mod-s4-p1 = 对铯（逸出功 2.14 eV），K_max = hf − φ，遏止电压 V_stop = K_max/e。400、450、500、550 nm 时最大动能 0.9596、0.6152、0.3397、0.1143 eV；V_stop 对 f 的斜率是 h/e = 4.135668e-15 V·s，反推 h = 6.626070e-34 J·s。
mod-s4-p2 = 阈值波长 hc/φ = 579.5 nm；遏止电压的线性关系是光子假设的检验。程序做同样的四点线性拟合并打印反推的 h。
mod-s5-title = 5 · 完整程序
mod-s5-p1 = 下面的程序用 C、JNI、Rust 计算塞曼分裂、弗兰克-赫兹能级间距、密立根电荷台阶与光电拟合。参考运行在 crates/mps-test/examples/modern_physics_dump.rs。
mod-s5-p2 = 常数取 CODATA 2018；油滴半径与铯逸出功是固定输入。这里不使用刚体求解器：这些是公式层参考计算。
mod-s6-title = 6 · 边界
mod-s6-p1 = 塞曼部分用正常效应 g = 1；自旋-轨道与超精细结构被省略。弗兰克-赫兹部分报告理想能级间距，不是完整电流曲线。密立根模型假设球形油滴、斯托克斯阻力和无对流。光电拟合用四个合成遏止电压；实验室中反向电流、接触电势和暗电流会展宽拟合。

mr-tag = / 近代物理 · 磁共振与光谱
mr-title = 磁共振与光谱：核磁共振、电子自旋共振、光泵与拉曼
mr-desc = 自旋共振与非弹性光散射：质子拉莫尔频率、电子 g 因子、光泵自旋极化与分子振动的拉曼位移。
mr-s1-title = 1 · 核磁共振
mr-s1-p1 = 质子 γ/2π = 42.577478518 MHz/T。1.5、3.0、7.0、11.7 T 时拉莫尔频率为 63.8662、127.7324、298.0423、498.1565 MHz。1 mT 射频场给出 90° 脉冲 t90 = 1/(4f1) = 5.872 μs；T2 = 100 ms 对应 3.183 Hz 线宽。
mr-s1-p2 = 40 mT/m 梯度跨 5 mm 层厚产生 8.5155 kHz 带宽，这是 MRI 的空间编码。脉冲序列测 T1/T2，FID 是时域信号；程序打印磁场、脉冲时间与梯度带宽。
mr-s2-title = 2 · 电子自旋共振
mr-s2-p1 = 未成对电子 g = 2.0023。9.5 GHz 时共振场 B = hf/(gμ_B) = 0.33899 T，即 X 波段条件。与核自旋的超精细耦合把单线分成多重线，g 位移反映局域电子环境。
mr-s2-p2 = 代码打印给定频率和 g 下的共振场；真实谱仪固定频率扫场，记录吸收的导数。
mr-s3-title = 3 · 光泵
mr-s3-p1 = 圆偏振 D1 光把碱金属原子抽运到拉伸自旋态。速率方程 dP/dt = Rp(1−P) − Rrel P 的稳态解 P = Rp/(Rp+Rrel)；Rp = 1e6 s^-1、Rrel = 1e4 s^-1 时 P = 0.9901。
mr-s3-p2 = 极化通过法拉第旋转或吸收读取；光泵是原子磁力计与极化靶的基础。速率模型忽略超精细相干振荡与光频移。
mr-s4-title = 4 · 拉曼光谱
mr-s4-p1 = 532 nm 激光波数 18796.99 cm^-1。位移 520、1580、2700 cm^-1 对应斯托克斯 547.14、580.82、621.23 nm 与反斯托克斯 517.68、490.75、465.18 nm。反/斯托克斯强度比 (ν_a/ν_s)^4 exp(−hcν_v/kT)：300 K 时为 0.103、1.004e-3、7.566e-6。
mr-s4-p2 = 520 cm^-1 是晶硅，1580 与 2700 cm^-1 是石墨烯 G 与 2D 带。斯托克斯更强是因为振动热布局；频移识别分子或晶格模式。
mr-s5-title = 5 · 完整程序
mr-s5-p1 = 下面的程序用 C、JNI、Rust 计算质子拉莫尔频率、脉冲定时、ESR 共振、光泵极化与拉曼位移。参考值在 crates/mps-test/examples/modern_physics_dump.rs。
mr-s5-p2 = 公式都是闭式；不使用刚体求解器。拉曼比使用 300 K 玻尔兹曼因子与 ν^4 散射因子。
mr-s6-title = 6 · 边界
mr-s6-p1 = 核磁部分是拉莫尔/磁场关系与标量弛豫线宽；没有积分布洛赫方程或完整脉冲序列。ESR 是各向同性 g 值，不含各向异性与超精细常数。光泵是二能级速率模型。拉曼强度忽略共振增强、偏振选择定则与仪器响应。

cm-tag = / 近代物理 · 凝聚态与材料
cm-title = 凝聚态：霍尔效应、高温超导、X射线衍射与扫描探针
cm-desc = 由霍尔电压读载流子类型与浓度、零电阻转变与 BCS 能隙、立方晶体的布拉格峰，以及 STM/AFM 成像的指数灵敏度。
cm-s1-title = 1 · 霍尔效应
cm-s1-p1 = 厚度 t 的样品：V_H = IB/(nqt)，R_H = 1/(nq)。n = 1e22 m^-3、I = 1 mA、B = 0.5 T、t = 0.1 mm 时 V_H = 3.121 mV、R_H = 6.2415e-4 m³/C。R_H 的符号电子为负、空穴为正。
cm-s1-p2 = 在已知 I、B、t 下测 V_H，可同时得到载流子类型（符号）与浓度（大小）。程序打印电子情形。
cm-s2-title = 2 · 高温超导
cm-s2-p1 = YBCO 的 Tc 约 92 K；低于 Tc 电阻降为零并排出磁通（迈斯纳效应，χ = −1）。弱耦合 BCS 能隙 2Δ = 3.528 k_B Tc，Tc = 92 K 时 Δ = 13.985 meV。一条教学 R(T) 曲线在 300、100、92、80 K 处为 R_n 的 1.000、1.000、0.667、0.000。
cm-s2-p2 = 零电阻与迈斯纳是超导的定义性特征。这里 R(T) 是 94 K 起始到 88 K 归零的教学插值，不是 d 波计算；真实铜氧化物还有伪能隙与相位涨落。
cm-s3-title = 3 · X射线衍射
cm-s3-p1 = 布拉格定律 nλ = 2d sinθ；立方晶格 d = a/√(h²+k²+l²)。Cu Kα（1.5406 Å）照 NaCl（a = 5.64 Å），(111)、(200)、(220)、(311) 的 2θ 为 27.367°、31.704°、45.449°、53.870°，d = 3.2563、2.8200、1.9940、1.7005 Å。
cm-s3-p2 = 峰位确定晶格常数；强度由结构因子与德拜-沃勒因子决定。程序打印四个反射的 d 与 2θ。
cm-s4-title = 4 · 扫描探针显微镜
cm-s4-p1 = STM 隧穿电流 I ∝ V exp(−2κd)，κ = √(2m_eφ)/ħ。φ = 4.5 eV 时 κ = 1.0868e10 m^-1，衰减长度 1/(2κ) = 0.0460 nm，间距变化 0.1 nm 时电流比 0.1138（约 8.8 倍）。AFM 悬臂 k = 0.1 N/m、偏转 0.1 nm 时力 F = 1e-11 N。
cm-s4-p2 = STM 测局域态密度，AFM 测力；两者都因隧穿/力随距离指数衰减而表面敏感。程序打印 STM 衰减与 AFM 力量级。
cm-s5-title = 5 · 完整程序
cm-s5-p1 = 下面的程序用 C、JNI、Rust 计算霍尔系数、BCS 能隙与 R(T) 教学值、四个 NaCl 衍射角以及 STM/AFM 尺度。参考运行在 crates/mps-test/examples/modern_physics_dump.rs。
cm-s5-p2 = 计算都是闭式；不使用刚体求解器。超导转变是唯象插值，并已在正文标明。
cm-s6-title = 6 · 边界
cm-s6-p1 = 霍尔部分假设单一载流子与均匀磁场，不建模混合导电或量子振荡。超导部分用 BCS 能隙与教学转变，不是材料特定的 d 波计算。XRD 用运动学近似，不含结构因子强度。STM/AFM 是一维隧穿/力尺度；完整成像需要标定针尖与锁相检测。

np-tag = / 近代物理 · 核物理与粒子物理
np-title = 核物理与粒子物理：穆斯堡尔、康普顿、μ子寿命与切伦科夫
np-desc = 无反冲核谱线、光子-电子散射、相对论 μ子存活率与切伦科夫光的速度阈值。
np-s1-title = 1 · 穆斯堡尔效应
np-s1-p1 = Fe-57 的 14.4 keV 谱线反冲能 E_R = E_γ²/(2Mc²) = 1.9527 meV，远大于 τ = 141 ns 对应的自然宽度 Γ = ħ/τ = 4.6682 neV。无反冲份额来自整个晶体承担动量；Γ 对应的多普勒速度 v = Γc/E = 0.0972 mm/s。
np-s1-p2 = 穆斯堡尔谱通过毫米每秒量级的源运动分辨 neV 量级的超精细位移；程序打印反冲、自然宽度与速度尺度。
np-s2-title = 2 · 康普顿散射
np-s2-p1 = λ' − λ = (h/(m_e c))(1 − cosθ)，h/(m_e c) = 2.4263 pm。λ = 0.1 nm、θ = 90° 时 Δλ = 2.4263 pm，λ' = 102.4263 pm，电子动能 K = hc/λ − hc/λ' = 0.2937 keV。
np-s2-p2 = 散射光子与反冲电子分享损失的能量；两者符合测量是实验标志。程序打印位移、散射波长与 K。
np-s3-title = 3 · μ子寿命
np-s3-p1 = μ子寿命 τ0 = 2.1969811 μs。β = 0.999 时 γ = 22.3663，实验室寿命 49.138 μs，飞行距离 14.717 km。从 10 km 出发的存活率 exp(−10/14.717) = 0.5069；没有时间膨胀时只有 2.51e-7。
np-s3-p2 = 这是宇宙线 μ子检验狭义相对论的经典实验：实验室寿命与衰变长度都乘以 γ。程序打印 γ、实验室寿命、飞行距离与两种存活率。
np-s4-title = 4 · 切伦科夫辐射
np-s4-p1 = βn > 1 发出切伦科夫光；cosθ = 1/(βn)。水中 n = 1.33，β_th = 0.7519、γ_th = 1.5168，电子阈值动能 0.264 MeV，μ子 54.60 MeV。β = 0.99 时锥角 40.58°。
np-s4-p2 = 阈值是速度而非能量条件；锥角随 β 增大并在 acos(1/n) 饱和。程序打印阈值与角度。
np-s5-title = 5 · 完整程序
np-s5-p1 = 下面的程序用 C、JNI、Rust 计算穆斯堡尔反冲/宽度、康普顿位移、μ子时间膨胀与切伦科夫阈值。参考运行在 crates/mps-test/examples/modern_physics_dump.rs。
np-s5-p2 = 公式用 CODATA 2018 常数；μ子与切伦科夫部分用电子和 μ子静质量。不使用刚体求解器。
np-s6-title = 6 · 边界
np-s6-p1 = 穆斯堡尔部分用理想反冲与自然宽度；不模拟晶格动力学、同质异能位移与磁分裂。康普顿是自由电子公式。μ子部分是单一指数与单一 γ，不含能损或产生谱。切伦科夫是阈值/角度关系，不是 Frank-Tamm 光子产额。

of-tag = / 近代物理 · 光学与前沿
of-title = 光学与前沿：全息、光镊与表面等离激元
of-desc = 用干涉图样记录波前、用聚焦光束俘获介电小球，以及用等离激元共振角读取表面结合。
of-s1-title = 1 · 激光全息
of-s1-p1 = 物光与参考光以角 θ 干涉，条纹间距 Λ = λ/(2 sin(θ/2))。λ = 532 nm、θ = 30° 时 Λ = 1.0277 μm。图样同时记录振幅与相位，因此照明后可重建三维波前。
of-s1-p2 = 厚乳胶增加布拉格选择性并形成体积全息；薄膜记录完整角谱。程序打印给定几何的条纹间距。
of-s2-title = 2 · 光镊
of-s2-p1 = 点偶极近似下，介电球的梯度刚度 k = 32KP a³/(n_m c w0⁴)，K = (n_p²−n_m²)/(n_p²+2n_m²)。P = 0.1 W、a = 0.5 μm、w0 = 1 μm、n_m = 1.33、n_p = 1.5 时 K = 0.0831，k = 8.339e-5 N/m。
of-s2-p2 = 梯度力超过散射力时，紧聚焦高斯光束给出三维稳定陷阱；较大颗粒用射线光学处理。程序打印对比因子与刚度。
of-s3-title = 3 · 表面等离激元共振
of-s3-p1 = Kretschmann 结构中等离激元波矢 k_sp = (ω/c)√(ε_m ε_d/(ε_m+ε_d))，与棱镜分量 n_p(ω/c)sinθ 匹配。633 nm 金 ε_m = −11.8、棱镜 n_p = 1.5、水 n_d = 1.33 时 θ = 74.086°；空气为 44.175°。
of-s3-p2 = 金属表面结合层会使共振角移动；复介电常数带来有限线宽。程序打印水和空气的角度，展示对介电环境的灵敏度。
of-s4-title = 4 · 完整程序
of-s4-p1 = 下面的程序用 C、JNI、Rust 计算全息条纹、光镊刚度和 SPR 角度。参考值在 crates/mps-test/examples/modern_physics_dump.rs。
of-s4-p2 = 计算都是闭式；不使用刚体求解器。光镊公式是点偶极极限，不是完整 Mie 计算。
of-s5-title = 5 · 边界
of-s5-p1 = 全息部分是双平面波条纹关系；完整物体重建需要数值衍射积分。光镊刚度是点偶极近似，不含散射力或像差。SPR 模型用金的实部介电常数；虚部决定共振宽度，这里没有画出。

ec-tag = / 极端条件 · 核技术应用
ec-title = 极端条件：超高压、低温、正电子湮没、CT 与等离子体
ec-desc = 用红宝石荧光读金刚石对顶砧压力、低温强磁场输运尺度、正电子在缺陷中的俘获，以及 X 射线衰减与等离子体参数。
ec-s1-title = 1 · 超高压物理
ec-s1-p1 = 砧面 0.3 mm 的金刚石对顶砧在 10 kN 下产生 141.47 GPa。红宝石荧光是压力计：P = (A/B)[(λ/λ0)^B − 1]，A = 1904 GPa、B = 7.665、λ0 = 694.24 nm；100 GPa 时 λ = 725.568 nm，位移 31.328 nm。同一压腔可达到石墨-金刚石与铁 α-ε 相变。
ec-s1-p2 = 压力来自力除以砧面面积，红宝石位移把光学测量变成压力读数。程序打印 10、50、100 GPa 下的压腔压力与红宝石波长。
ec-s2-title = 2 · 低温与强磁场
ec-s2-p1 = 4.2 K 时 kT = 0.3619 meV；10 T 下自由电子回旋能量 ħω_c = 1.158 meV（279.92 GHz），磁长度 l_B = √(ħ/(eB)) = 8.113 nm。这些尺度决定量子振荡与磁输运的分辨率。
ec-s2-p2 = 液氦浴抑制热展宽，磁场使轨道量子化；程序打印 kT、回旋能量、频率与磁长度。真实测量还要加上材料有效质量与朗道能级展宽。
ec-s3-title = 3 · 正电子湮没寿命
ec-s3-p1 = 两态俘获模型取体寿命 τ_b = 150 ps、缺陷寿命 τ_d = 350 ps、俘获率 κ = 1 ns^-1。短分量 τ_1 = 1/(λ_b+κ) = 130.4 ps，缺陷强度 I_2 = κ/(λ_b−λ_d+κ) = 0.2079，τ_2 = 350 ps。
ec-s3-p2 = 正电子与电子湮没；开体积缺陷会俘获它并延长寿命，因此 I_2 与 τ_2 测空位浓度和尺寸。程序打印两个寿命与缺陷强度。
ec-s4-title = 4 · CT 成像与等离子体特性
ec-s4-p1 = CT 衰减 I = I0 exp(−μx)；μ = 0.04 cm^-1、x = 5 cm 时 I/I0 = 0.8187；水的 μ_water = 0.02 cm^-1 时亨氏单位 HU = 1000(μ−μ_water)/μ_water = 1000。n_e = 1e18 m^-3、T_e = 10 eV 的等离子体德拜长度 23.51 μm、等离子体频率 8.979 GHz。
ec-s4-p2 = CT 由多角度投影重建衰减图；等离子体尺度决定电荷屏蔽与集体响应。程序打印衰减、亨氏单位与两个等离子体参数。
ec-s5-title = 5 · 完整程序
ec-s5-p1 = 下面的程序用 C、JNI、Rust 计算金刚石对顶砧压力与红宝石位移、低温强磁场尺度、正电子俘获参数与 CT/等离子体值。参考运行在 crates/mps-test/examples/frontier_physics_dump.rs。
ec-s5-p2 = 这些是公式层参考计算；不使用刚体求解器。数值是用于显式展示尺度的参数选择，不是特定装置拟合。
ec-s6-title = 6 · 边界
ec-s6-p1 = 金刚石压腔假设均匀力、无压力梯度；红宝石标度是经验标定。低温部分用自由电子质量与单一朗道尺度。正电子模型只有体态与一个缺陷态。CT 用单能衰减系数；等离子体是冷、无碰撞的双参数模型。

qi-tag = / 量子信息 · 精密测量
qi-title = 量子信息：纠缠光子、量子密钥分发、NV 色心与 Paul 离子阱
qi-desc = 贝尔不等式违背、BB84 密钥率、金刚石自旋传感与射频离子阱的稳定性。
qi-s1-title = 1 · 纠缠光子
qi-s1-p1 = II 型 SPDC 产生偏振纠缠贝尔态 (|HH>+|VV>)/√2。可见度 V 下 CHSH 参数 S = 2√2 V：V = 1.00、0.95、0.90 时分别为 2.8284、2.6870、2.5456，均超过经典界 2。违背要求 V > 1/√2 = 0.707。
qi-s1-p2 = 四个检偏设置下的符合计数给出 E(a,b)；组合 S = E(a,b) − E(a,b') + E(a',b) + E(a',b') 完成贝尔检验。程序打印三个可见度下的 S。
qi-s2-title = 2 · 量子计算与量子密钥分发
qi-s2-p1 = 量子比特是二能级系统；Hadamard 门 H 把 |0> 映到 (|0>+|1>)/√2。BB84 中量子比特误码率 Q = 0.03 时二元熵 H2 = 0.1944，渐近密钥率 1−2H2 = 0.6112。Q 超过 11% 时协议中止。
qi-s2-p2 = 量子计算用门和测量操控这样的叠加；BB84 使用非正交基，窃听者的测量会扰动密钥。程序打印熵与密钥率。
qi-s3-title = 3 · NV 色心量子传感
qi-s3-p1 = 金刚石 NV 色心的自旋三重态基态零场分裂 D = 2.87 GHz。旋磁比 γ/2π = 28.025 MHz/T，所以 10 μT 磁场把 m_s = ±1 线各移动 280.25 Hz、双线分裂 560.5 Hz；1 mT 时分裂 56.05 kHz。ODMR 与自旋回波可在纳米尺度读取磁场、温度与应变。
qi-s3-p2 = 基态哈密顿量 H = D S_z² + γ B S_z，2.87 GHz 的光探测共振是读出。程序打印三个磁场下的塞曼分裂。
qi-s4-title = 4 · Paul 离子阱
qi-s4-p1 = 射频四极阱服从 Mathieu 方程；40Ca+ 离子在 r0 = 0.5 mm、V0 = 100 V、Ω/2π = 20 MHz 时稳定性参数 q = 2eV0/(m r0² Ω²) = 0.1222。久期频率 ω_s = (q/√2)Ω，即 1.728 MHz。
qi-s4-p2 = 稳定囚禁要求 q 约小于 0.908；激光冷却后可到运动基态，使离子成为量子比特。程序打印 q 与久期频率。
qi-s5-title = 5 · 完整程序
qi-s5-p1 = 下面的程序用 C、JNI、Rust 计算 CHSH 值、BB84 密钥率、NV 塞曼分裂与 Paul 阱稳定性参数。参考运行在 crates/mps-test/examples/frontier_physics_dump.rs。
qi-s5-p2 = 这些是公式层参考计算。贝尔检验是可见度模型；QKD 密钥率是渐近值；离子阱用 q≪1 的赝势近似。
qi-s6-title = 6 · 边界
qi-s6-p1 = 纠缠部分不模拟 SPDC 或探测漏洞。QKD 密钥率忽略有限密钥、基筛选与安全性证明；量子比特部分不是门级量子线路模拟。NV 部分用单自旋与各向同性 g 因子；超精细与应变被省略。Paul 阱是单离子赝势估计，不是完整射频腔模拟。

mo-tag = / 光信息 · 现代光学
mo-title = 光信息与现代光学：非线性光学、涡旋光、光力学与太赫兹
mo-desc = 二倍频与和频、轨道角动量、辐射压力，以及毫米波太赫兹波段。
mo-s1-title = 1 · 非线性光学
mo-s1-p1 = 具有二阶非线性极化率介质中，两个 ω 光子合成 2ω（倍频）或 ω1+ω2（和频）。1064 nm 泵浦给出 532 nm；1064 nm + 532 nm 给出 354.7 nm。高效转换要求相位匹配 Δk = 2k_ω − k_2ω = 0；否则相干长度 π/Δk，信号振荡。
mo-s1-p2 = 二阶极化 P(2) = ε0χ(2)E² 使转换强度随泵浦平方增长；角度、温度与周期极化调节相位失配。程序打印倍频/和频波长。
mo-s2-title = 2 · 涡旋光
mo-s2-p1 = 拉盖尔-高斯模式每光子携带轨道角动量 lħ，方位相位 exp(ilφ)，轴上相位奇点。叉形全息或螺旋相位板写入 l；OAM 分析器把它转回高斯。0.1 W、532 nm、l=1 光束的力矩 lP/ω = 2.824e-17 N·m，约 2.678e17 光子/秒。
mo-s2-p2 = OAM 复用利用正交 l 信道增加链路容量；力矩可旋转微观粒子。程序打印给定光束的力矩与光子率。
mo-s3-title = 3 · 光力学
mo-s3-p1 = 吸收靶受力 P/c，反射靶 2P/c。0.1 W 时为 3.336e-10 N 与 6.671e-10 N；1 W 时为 3.336e-9 N 与 6.671e-9 N。聚焦高斯光束还提供光镊的梯度力（T·77：给定 0.1 W 陷阱 8.339e-5 N/m）。
mo-s3-p2 = 准直光束的辐射压力与聚焦光束的梯度力是光的两种力学作用。程序打印吸收与反射力；光镊刚度见 T·77。
mo-s4-title = 4 · 太赫兹产生与探测
mo-s4-p1 = 太赫兹位于微波与红外之间，约 0.1–10 THz。1 THz 时波长 0.300 mm、光子能量 4.136 meV、等效温度 47.99 K。产生用光电导天线、光学整流或差频；探测用电光采样或测辐射热计。
mo-s4-p2 = 低光子能量使 THz 对声子、水和自由载流子敏感，也使热探测困难；时域光谱在时间域测脉冲再傅里叶变换。程序打印波长、光子能量与温度。
mo-s5-title = 5 · 完整程序
mo-s5-p1 = 下面的程序用 C、JNI、Rust 计算倍频/和频波长、涡旋力矩与光子率、辐射压力与 1 THz 尺度。参考运行在 crates/mps-test/examples/frontier_physics_dump.rs。
mo-s5-p2 = 计算都是闭式。非线性部分不建模特定晶体；涡旋与辐射压力部分用给定理想光束。
mo-s6-title = 6 · 边界
mo-s6-p1 = 非线性部分打印波长关系，不是耦合波传播；χ(2)、相位匹配带宽与损伤阈值被省略。涡旋部分是单模 OAM 关系，不是完整叉形全息衍射计算。光力是平面波极限，不含散射或像差。THz 部分是波段尺度，不是产生/探测效率模型。

ff-tag = / 科研前沿 · 大型装置
ff-title = 前沿平台：暗物质探测、中微子实验与原子干涉仪
ff-desc = WIMP-核反冲、长基线中微子振荡概率与 100 m 原子干涉仪的尺度。
ff-s1-title = 1 · 暗物质直接探测
ff-s1-p1 = LZ 与 DarkSide-20k 在液氙或液氩中寻找 WIMP-核散射。100 GeV/c² 的 WIMP 以 220 km/s 撞氙核，最大反冲能 26.66 keV；E_R = 2m_χ²m_N/(m_χ+m_N)² v²。反冲是信号，放射性纯度与否决控制本底。
ff-s1-p2 = 探测器是吨级有效质量的投影室，需要长曝光；正信号将是核反冲超出。程序打印给定质量与速度下的最大反冲。
ff-s2-title = 2 · 中微子实验
ff-s2-p1 = DUNE（基线 1300 km）与 Hyper-K（295 km）测中微子振荡。外观道 P(ν_μ→ν_e) 正比于 sin²2θ13 sin²(1.267Δm²L/E)。Δm² = 2.5e-3 eV²、L = 1300 km、E = 3 GeV 时相位 1.3726，sin²2θ13 = 0.085 时 P = 0.0817。
ff-s2-p2 = 质量顺序与 CP 相位从出现/反出现不对称读出；物质效应会修正地球中的振荡。程序打印相位与领头出现概率。
ff-s3-title = 3 · 原子干涉仪
ff-s3-p1 = MAGIS-100 用 100 m 基线与 Rb-87（780 nm）光脉冲原子干涉。反冲速度 ħk/m = 5.880 mm/s；T = 1 s 自由下落 4.905 m，引力相位 k g T² = 7.902e7 rad。长基线使干涉仪对超轻暗物质与等效原理检验敏感。
ff-s3-p2 = 激光脉冲分裂、转向并复合原子波包；相位移动测加速度与暗物质耦合。程序打印反冲速度、自由下落距离与引力相位。
ff-s4-title = 4 · 完整程序
ff-s4-p1 = 下面的程序用 C、JNI、Rust 计算 WIMP 反冲、中微子出现概率与 Rb 原子干涉尺度。参考运行在 crates/mps-test/examples/frontier_physics_dump.rs。
ff-s4-p2 = 公式是领头阶。装置实际灵敏度取决于曝光、本底、系统误差与完整振荡分析。
ff-s5-title = 5 · 边界
ff-s5-p1 = 暗物质部分是单次弹性反冲，不是完整探测器模拟或限制曲线。中微子部分用两味出现公式；三味、物质、CP 与探测器效应被省略。原子干涉部分是反冲/相位尺度，不是完整光脉冲模拟或暗物质信号模型。

ap-tag = / 通识与应用物理
ap-title = 通识与应用物理：能源、传感、生活与高速摄影
ap-desc = 九个课堂与技术实验：磁耦合谐振无线电能传输、燃料电池、风力发电、激光雷达、AMR 传感器、磁悬浮、人眼模型、空气热机与高速摄影。
ap-s1-title = 1 · 磁耦合谐振式无线电能传输
ap-s1-p1 = 两个相同线圈 L = 100 μH，在 f0 = 1/(2π√(LC)) 谐振；100 kHz 时所需电容 25.330 nF。R = 0.628 Ω 时 Q = ωL/R = 100.05，k = 0.1、kQ = 10.005；对称谐振器效率 k²Q²/(1+√(1+k²Q²))² = 0.8191。
ap-s1-p2 = 传输是近场磁耦合；效率随 kQ 增大，线圈失谐会下降。程序打印调谐电容、品质因数、kQ 与效率。
ap-s2-title = 2 · 氢氧燃料电池
ap-s2-p1 = H2 + 1/2 O2 → H2O 的 ΔG = −237.13 kJ/mol、ΔH = −285.83 kJ/mol；n = 2 电子时可逆电压 E = −ΔG/(nF) = 1.2288 V。热力学效率 ΔG/ΔH = 0.8296，1 A 时输出 1.2288 W。
ap-s2-p2 = 吉布斯自由能决定电压；不可逆性使实际效率降到约 50–60%。程序打印可逆电压、效率与 1 A 功率。
ap-s3-title = 3 · 风力发电
ap-s3-p1 = 直径 80 m 的风轮面积 5026.5 m²。ρ = 1.225 kg/m³、v = 12 m/s 时风功率 1/2ρAv³ = 5.320 MW；贝兹极限 16/27 = 0.5926，Cp = 0.45 时输出 2.394 MW。
ap-s3-p2 = 功率随速度立方增长，贝兹极限给出气动上限。程序打印面积、风功率、Cp = 0.45 输出与贝兹值。
ap-s4-title = 4 · 激光雷达
ap-s4-p1 = 脉冲飞行时间激光雷达 d = cΔt/2：20 ns 脉冲对应 2.998 m。调频连续波激光雷达距离分辨率 c/(2B)：B = 1 GHz 时 0.1499 m。波长与探测定时决定实际分辨率。
ap-s4-p2 = 程序打印脉冲测距与 FMCW 分辨率；1550 nm 波段常用于人眼安全的车载系统。
ap-s5-title = 5 · 各向异性磁阻传感器测磁场
ap-s5-p1 = AMR 元件满足 R(θ) = R0[1+Δcos²θ]，θ 是电流与磁化方向夹角。R0 = 1000 Ω、Δ = 0.025 时，0°、45°、90° 的电阻为 1025.00、1012.50、1000.00 Ω。惠斯通电桥把电阻变化转成电压。
ap-s5-p2 = 45° 偏置给出最大斜率，电桥抵消共模电阻。程序打印三个电阻值。
ap-s6-title = 6 · 电激励磁悬浮
ap-s6-p1 = 极面积 A、磁感应强度 B 的电磁铁产生 F = B²A/(2μ0)；B = 0.5 T、A = 0.01 m² 时 994.72 N。5 mm 气隙维持 B = 0.5 T 需要 NI = Bg/μ0 = 1989.4 安匝。
ap-s6-p2 = 安匝决定线圈电流；反馈与涡流轨道提供稳定悬浮。程序打印力与所需安匝。
ap-s7-title = 7 · 人眼模型
ap-s7-p1 = 屈光力 60 D 的简化眼在空气中 f = 1/P = 16.67 mm；玻璃体 n = 1.336 中像方焦距 n/P = 22.27 mm。轴长 24 mm 时远点 1/(P−n/L) = 0.231 m，因此模型为近视，需要 −4.33 D 矫正。
ap-s7-p2 = 角膜与晶状体提供屈光力；轴长与折射率决定聚焦。程序打印两个焦距、远点与眼镜矫正。
ap-s8-title = 8 · 空气热机
ap-s8-p1 = 卡诺极限 η = 1−Tc/Th。Tc = 300 K，Th = 373、353、473 K 时效率 0.1957、0.1501、0.3658。真实模型热机存在不可逆、有限换热与摩擦，效率更低。
ap-s8-p2 = 空气热机展示温差转功；程序打印三个卡诺值。
ap-s9-title = 9 · 高速摄影力学
ap-s9-p1 = 1000 fps、快门 1/4000 s 拍 10 m/s 物体，运动模糊 2.500 mm，帧间位移 10.000 mm。10,000 fps、1/40,000 s 时模糊降到 0.250 mm，位移 1.000 mm。
ap-s9-p2 = 曝光决定模糊，帧率决定位移；两者都要按事件选择。程序打印两种设置的模糊与帧位移。
ap-s10-title = 10 · 完整程序
ap-s10-p1 = 下面的程序用 C、JNI、Rust 计算无线电能调谐与效率、燃料电池电压、风电、激光雷达测距、AMR 电阻、磁悬浮力、人眼矫正、卡诺效率与高速摄影模糊。参考运行在 crates/mps-test/examples/applied_frontier_dump.rs。
ap-s10-p2 = 数值是闭式参考计算；不使用刚体求解器。WPT 效率是对称谐振器模型，人眼是简化眼模型。
ap-s11-title = 11 · 边界
ap-s11-p1 = WPT 模型忽略线圈几何、趋肤/邻近损耗与失准。燃料电池用可逆热力学，忽略活化、欧姆与浓差损失。风电是均匀风速 Cp 模型。激光雷达是分辨率关系，不是链路预算。AMR 是单畴电阻曲线，不含磁滞。磁悬浮是静态力平衡，不含涡流动力学。人眼模型是旁轴单色。空气热机是卡诺极限。高速摄影假设匀速直线且无卷帘快门。

qf-tag = / 量子基础 · 思想实验
qf-title = 量子基础：反冲狭缝、物质波尺度、正电子素衍射与类时 Unruh
qf-desc = 爱因斯坦-玻尔互补性的实现、物质波向更大质量的推进、正电子素衍射与加速辐射的囚禁离子模拟。
qf-s1-title = 1 · 爱因斯坦-玻尔反冲狭缝
qf-s1-p1 = 光镊俘获的单个 Rb-87 原子是可移动狭缝：λ = 780 nm 给出反冲动量 ħk、速度 5.880 mm/s、反冲能 2.498e-30 J（3.769 kHz、1.809e-7 K）。路径信息与干涉可见度互补：路径信息越强，狭缝反冲越大，条纹对比度越低。
qf-s1-p2 = 程序打印反冲速度、反冲能、反冲频率与反冲温度。实际实验组合光镊、物质波干涉仪与态读出；这里给出单光子反冲尺度。
qf-s2-title = 2 · 更大质量的物质波干涉
qf-s2-p1 = 德布罗意波长 λ = h/(mv) 决定干涉尺度。100 eV 电子 λ = 0.1226 nm；C60（720 u）200 m/s 时 2.7711 pm；2000 原子钠团簇 100 m/s 时 86.746 fm。每一步都把量子干涉推向更大质量和更小波长。
qf-s2-p2 = 程序打印三个波长。电子是常规物质波探针；C60 与钠团簇需要强源、长基线与精细的退相干控制。
qf-s3-title = 3 · 正电子素物质波衍射
qf-s3-p1 = 正电子素是电子-正电子束缚态，质量 2m_e。10 eV 动能时德布罗意波长 0.2742 nm，与晶体或纳米光栅尺度相当。正电子素束衍射检验物质-反物质体系的物质波干涉。
qf-s3-p2 = 程序打印 10 eV 波长；实际束流需要产生、冷却并用符合或湮没技术探测。
qf-s4-title = 4 · 类时 Unruh 效应模拟
qf-s4-p1 = 加速观测者看到温度 T = ħa/(2πck_B) 的 Unruh 热浴。a = 1e18、1e20 m/s² 时温度为 4.055 mK、0.4055 K。囚禁离子调制内部时钟可复现同样的固有时响应，而无需真实加速。
qf-s4-p2 = 离子时钟调制扮演加速世界线；程序打印两个 Unruh 温度。这是类时 Unruh 效应的模拟，不是被加速的离子。
qf-s5-title = 5 · 完整程序
qf-s5-p1 = 下面的程序用 C、JNI、Rust 计算 Rb 反冲、电子/C60/钠物质波、正电子素波长与 Unruh 温度。参考运行在 crates/mps-test/examples/applied_frontier_dump.rs。
qf-s5-p2 = 这些是公式层参考计算。反冲狭缝与 Unruh 部分是尺度模型，不是完整干涉仪或离子阱模拟。
qf-s6-title = 6 · 边界
qf-s6-p1 = 反冲狭缝部分用单光子反冲，不模拟光镊势或条纹可见度曲线。物质波部分是德布罗意关系，不是退相干模型。正电子素衍射是波长估计，不是束线模拟。Unruh 部分是热公式；阱调制细节与探测器响应未建模。

lf-tag = / 大型装置上的基础物理
lf-title = 大型装置基础物理：ALADDIN 电偶极矩、ISOLDE 银同位素质量与 nTOF
lf-desc = 直接测量电偶极矩、为 r-过程测量放射性银同位素质量，以及 185 m 束线上的中子飞行时间。
lf-s1-title = 1 · ALADDIN 电偶极矩搜寻
lf-s1-p1 = 永久电偶极矩 d 使能量依赖场方向：ΔE = dE，进动频率移动 Δf = 2dE/h。d = 1e-26 e·cm、E = 1e6 V/m 时 Δf = 4.836e-8 Hz、ΔE = 1e-22 eV。如此小的位移需要长自旋相干时间与系统误差控制。
lf-s1-p2 = ALADDIN 类测量寻找粒子的 CP 破坏永久电偶极矩；程序打印基准 d 与 E 下的频率和能量位移。
lf-s2-title = 2 · ISOLDE 富中子银同位素
lf-s2-p1 = ISOLDE 测量 129Ag、130Ag 等富中子银同位素质量。129Ag 是 N=82 的 r-过程等待点核，其质量决定中子分离能与路径上的 Q 值。7 T 的 Penning 阱中 A=130 离子的回旋频率 f_c = qB/(2πm) = 0.8269 MHz；1 keV 质量变化对应 0.0068 Hz。
lf-s2-p2 = 中子星合并与超新星中的 r-过程依赖 N=82 附近的质量与半衰期；高精度 Penning 阱质量降低核不确定度。程序打印回旋频率与 1 keV 频移。
lf-s3-title = 3 · nTOF 中子飞行时间
lf-s3-p1 = CERN n_TOF 用 185 m 飞行路径把飞行时间转为能量：E = ½m_n(L/t)²。1 eV 中子到达需 13.375 ms，1 keV 需 0.423 ms。时间标记束覆盖 meV 到 GeV，用于俘获与裂变测量。
lf-s3-p2 = 程序打印 1 eV 与 1 keV 的飞行时间与速度。宽能量范围使 n_TOF 适用于天体反应率与核数据。
lf-s4-title = 4 · 完整程序
lf-s4-p1 = 下面的程序用 C、JNI、Rust 计算电偶极矩的频率/能量位移、Penning 阱回旋频率与 nTOF 飞行时间。参考运行在 crates/mps-test/examples/applied_frontier_dump.rs。
lf-s4-p2 = 公式是领头阶参考计算。电偶极矩基准是示例性的；ISOLDE 与 nTOF 部分展示测量尺度，不是装置数据分析。
lf-s5-title = 5 · 边界
lf-s5-p1 = 电偶极矩部分是单自旋-1/2 能量位移，不是完整 Ramsey 或共磁力计序列。ISOLDE 部分用一个离子质量与 1 keV 位移；核结构、产生与 r-过程网络细节未建模。nTOF 部分是理想飞行路径的非相对论飞行时间关系。

sp-tag = / 实验补遗 · 单光子与磁光
sp-title = 单光子、磁光与干涉实验
sp-desc = 单光子双缝、法拉第旋转、磁扭秤与法布里-珀罗腔，选材参考 MIT Junior Lab 与 TeachSpin 实验目录。
sp-s1-title = 1 · 一次一个光子的双缝干涉
sp-s1-p1 = λ = 632.8 nm、缝距 d = 0.1 mm、屏距 L = 1 m 时条纹间距 λL/d = 6.328 mm。该波长 1 pW 光束每秒含 3.186e6 个光子；衰减到每秒几千个并用光子计数探测器积分，可看到逐个事件累积出的干涉图样。
sp-s1-p2 = 图样不是光子-光子干涉；每次探测是局域事件，条纹在统计中浮现。程序打印条纹间距与 1 pW 光子率。
sp-s2-title = 2 · 法拉第旋转
sp-s2-p1 = 沿传播方向的磁场使偏振旋转 θ = VBL。熔融石英 V = 4.4 rad/(T·m)，B = 0.5 T、L = 0.1 m 时 θ = 0.220 rad（12.61°）。旋转对磁场方向敏感，是光隔离器与磁光传感器的基础。
sp-s2-p2 = 费尔德常数依赖波长与材料；程序打印给定玻璃与磁场的旋转角。
sp-s3-title = 3 · 磁力矩与扭秤
sp-s3-p1 = 磁偶极 m = 1e-3 A·m² 在 B = 0.5 T 中受力矩 τ = mB = 5.000e-4 N·m。扭转纤维 κ = 1e-3 N·m/rad、转动惯量 I = 1e-5 kg·m² 时周期 T = 2π√(I/κ) = 0.628 s。平衡偏转标定磁矩。
sp-s3-p2 = 扭秤把磁力矩转成光学角度；程序打印力矩与自由周期。
sp-s4-title = 4 · 法布里-珀罗干涉
sp-s4-p1 = 腔长 L = 10 mm 的自由光谱范围 FSR = c/(2L) = 14.990 GHz（633 nm 处 0.0200 nm）。镜面反射率 R = 0.95 时精细度 F = π√R/(1−R) = 61.24，分辨率 244.8 MHz。
sp-s4-p2 = 腔透射窄峰；扫描腔长或波长可分辨精细与超精细结构。程序打印 FSR、精细度与分辨率。
sp-s5-title = 5 · 完整程序
sp-s5-p1 = 下面的程序用 C、JNI、Rust 计算双缝条纹、法拉第旋转、磁扭秤周期与法布里-珀罗参数。参考运行在 crates/mps-test/examples/advanced_lab_supplement_dump.rs。选材参考 MIT Junior Lab 8.13/8.14 与 TeachSpin 的双缝、法拉第旋转、磁力矩和法布里-珀罗仪器。
sp-s5-p2 = 公式是闭式参考计算；不使用刚体求解器。
sp-s6-title = 6 · 边界
sp-s6-p1 = 双缝部分是理想条纹公式，不是光子计数模拟。法拉第旋转用单一波长下的单一费尔德常数，忽略温度与色散。扭秤是线性无阻尼。法布里-珀罗部分用平面镜，忽略吸收与镜面相位色散。

nc-tag = / 实验补遗 · 噪声与量子控制
nc-title = 噪声、锁相检测与量子控制
nc-desc = 用约翰逊噪声与散粒噪声做计量、锁相检测与 Hahn 自旋回波，选材参考 TeachSpin 的噪声基础与量子控制仪器。
nc-s1-title = 1 · 约翰逊噪声
nc-s1-p1 = 温度 T 的电阻 R 有 V_rms = √(4k_BTRB)。R = 1 MΩ、T = 300 K、B = 10 kHz 时 V_rms = 12.872 μV。测量它随 R、T 与带宽的变化可得玻尔兹曼常量，并检验涨落-耗散关系。
nc-s1-p2 = 程序打印给定电阻、温度与带宽下的均方根电压。真实测量还要考虑放大器噪声与输入电容。
nc-s2-title = 2 · 散粒噪声
nc-s2-p1 = 由分立电子携带的电流 I 有 I_rms = √(2eIB)。I = 1 nA、B = 10 kHz 时 I_rms = 1.790 pA；I = 1 μA 时 56.607 pA。线性电流依赖把散粒噪声与热噪声分开，并给出 e 的测量。
nc-s2-p2 = 程序打印 B = 10 kHz 下两个散粒噪声电流；电流源必须安静，放大器带宽要明确。
nc-s3-title = 3 · 锁相检测
nc-s3-p1 = 锁相放大器把信号与参考相乘并低通。时间常数 τ = 1 s 时等效噪声带宽 1/(4τ) = 0.250 Hz。相比 100 kHz 带宽，噪声降低 √(100000/0.25) = 632.5，这正是从宽带噪声中恢复弱信号的原因。
nc-s3-p2 = 锁相还测相位；程序打印等效带宽与降低倍数。它是调制光学、磁学与输运实验的标准探测器。
nc-s4-title = 4 · 自旋回波与量子控制
nc-s4-p1 = Hahn 回波用 π/2 − τ − π − τ − π/2；退相位被重聚，回波幅度 exp(−2τ/T2)。T2 = 1 ms 时 τ = 0.5 ms 给出 0.3679，τ = 0.1 ms 给出 0.8187。Rabi、Ramsey 与回波序列是自旋量子控制的基本操作。
nc-s4-p2 = 程序打印两个回波幅度；实验室中要标定脉冲长度与相位并对回波串做傅里叶分析。
nc-s5-title = 5 · 完整程序
nc-s5-p1 = 下面的程序用 C、JNI、Rust 计算约翰逊电压、散粒噪声电流、锁相带宽/降低倍数与自旋回波幅度。参考运行在 crates/mps-test/examples/advanced_lab_supplement_dump.rs。
nc-s5-p2 = 选材参考 TeachSpin 的噪声基础与量子控制仪器，以及 MIT Junior Lab 对噪声计量的强调。
nc-s6-title = 6 · 边界
nc-s6-p1 = 约翰逊噪声用均匀温度电阻，不含过剩 1/f 噪声；散粒噪声假设安静泊松电流。锁相是一阶低通模型。自旋回波是单指数 T2，不是完整主方程或脉冲形状模拟。

cu-tag = / 实验补遗 · 凝聚态与激光
cu-title = 量子霍尔、约瑟夫森/SQUID、超声与二极管激光光谱
cu-desc = 量子化霍尔电阻、约瑟夫森磁通量子、脉冲回波超声与多普勒增宽的 Rb D2 线。
cu-s1-title = 1 · 量子霍尔效应
cu-s1-p1 = 强磁场中的二维电子气满足 R_xy = R_K/i，R_K = h/e² = 25812.807 Ω，平台上 R_xx 为零。i = 1 平台是电阻标准；对 h/e² 的精密检验是量子霍尔效应的计量标志。
cu-s1-p2 = 程序打印冯·克利青常数。平台需要二维电子气、低温度和强磁场；代码是量子化关系，不是朗道能级输运计算。
cu-s2-title = 2 · 约瑟夫森效应与 SQUID
cu-s2-p1 = 约瑟夫森结用 V = (h/2e)f 把频率转为电压；磁通量子 Φ0 = h/(2e) = 2.067834e-15 Wb。1 GHz 驱动给出 2.0678 μV。SQUID 测量超导环中的磁通，可达每根号赫兹的 Phi0 的一小部分。
cu-s2-p2 = 程序打印 Φ0 与 1 GHz 电压。约瑟夫森关系是电压标准；SQUID 是双结构成的超灵敏磁力计。
cu-s3-title = 3 · 超声
cu-s3-p1 = 水中 c = 1480 m/s；1 MHz 波长 λ = 1.48 mm。0.1 m 样品脉冲回波时间 2L/c = 135.1 μs。同样的飞行时间原理用于探伤与测厚。
cu-s3-p2 = 程序打印脉冲回波时间与 1 MHz 波长。换能器带宽、衰减与耦合决定实际分辨率。
cu-s4-title = 4 · 二极管激光光谱
cu-s4-p1 = Rb D2 线 780.241 nm，即 384.2306 THz。300 K 时热多普勒宽度 511.0 MHz（Rb-87 的 FWHM），远大于自然线宽；饱和吸收可恢复亚多普勒超精细结构。扫描二极管激光与 Rb 气室构成紧凑频率参考。
cu-s4-p2 = 程序打印 D2 频率与多普勒宽度。激光扫描把时间转为频率；气室提供绝对参考。
cu-s5-title = 5 · 完整程序
cu-s5-p1 = 下面的程序用 C、JNI、Rust 计算冯·克利青电阻、磁通量子与 1 GHz 电压、超声脉冲回波时间与 Rb D2 多普勒宽度。参考运行在 crates/mps-test/examples/advanced_lab_supplement_dump.rs。选材参考 TeachSpin 的凝聚态、超声与二极管激光仪器以及 MIT Junior Lab 清单。
cu-s5-p2 = 公式是闭式参考计算；不使用刚体求解器。
cu-s6-title = 6 · 边界
cu-s6-p1 = 量子霍尔部分是量子化关系，不是无序/边缘态输运模型。约瑟夫森部分是理想电压-频率关系；SQUID 噪声与结电容被省略。超声用单一声速，不含衰减。二极管激光部分用热高斯多普勒分布，不模拟饱和吸收或超精细泵浦。

ft-tag = / 论坛实战 · 桌面实验
ft-title = 来自 Physics Stack Exchange 的桌面实验：光、声、耦合与冷却
ft-desc = 旋转镜测光速、光栅测激光笔波长、硬币落地声的质量谜题、耦合摆、乒乓/水杯弹跳与咖啡加勺冷却。
ft-s1-title = 1 · 旋转镜测光速
ft-s1-p1 = 光程 L = 10 m 的往返时间 t = 2L/c = 66.71 ns。镜面以 ω = 1000 rad/s 转动时，回光偏转 2ωt = 1.334e-4 rad；1 m 力臂上光点移动 0.133 mm。傅科旋转镜法把这一小位移转成 c。
ft-s1-p2 = 程序打印往返时间、偏转与光点位移。实际实验需要以相近精度知道 L 与 ω，并平均掉振动。
ft-s2-title = 2 · 用光栅测激光笔波长
ft-s2-p1 = 600 线/mm 光栅的 d = 1.667 μm。λ = 650 nm 时，m = 1 给出 sinθ = 0.39、θ = 22.95°；m = 2 给出 51.26°。用直尺与 CD 类光栅测角度和级次即可求波长。
ft-s2-p2 = 程序打印两个衍射角。实际激光笔在 635–670 nm；角度-波长映射就是标定曲线。
ft-s3-title = 3 · 硬币落地声不是质量测量
ft-s3-p1 = 硬币从 1 m 落下，落地速度 4.429 m/s。假设接触刚度 k = 1e6 N/m、质量 5.67 g，接触时间 π√(m/k) = 2.366e-4 s，给出约 2113.6 Hz 的冲击谱。频率同时依赖 k、几何与模式，不能只从声音推出质量。
ft-s3-p2 = 程序打印落地速度、接触时间与模型频率；它是对反问题的提醒，不是秤的读数。论坛问题正是因为缺少刚度信息而无唯一答案。
ft-s4-title = 4 · 耦合摆与简正模
ft-s4-p1 = 两个长 1 m、质量 0.2 kg 的摆由 k = 0.5 N/m 的弹簧耦合，对称与反对称频率为 f1 = 0.4985 Hz、f2 = 0.6125 Hz；拍周期 1/(f2−f1) = 8.772 s。带集中质量的金属丝在合适张力下也会出现同样的简正模分裂。
ft-s4-p2 = 程序打印两个模频率与拍周期。耦合振子图景解释了能量为何在两个摆之间来回转移。
ft-s5-title = 5 · 乒乓与一杯水
ft-s5-p1 = 小球从 0.5 m 落下达到 3.132 m/s。若杯撞击使水以同速向上回弹，与 0.1 kg 有效水质量弹性碰撞后，2.7 g 小球以 9.067 m/s 弹出，能升到 4.190 m。这个理想模型说明轻球如何从较重回弹质量获得能量。
ft-s5-p2 = 程序打印下落速度、回弹与上升高度；真实水杯还会向桌面耗散，水柱也不是刚体。
ft-s6-title = 6 · 咖啡加勺冷却
ft-s6-p1 = 集总模型：0.25 kg 咖啡（cp = 4180 J/kg/K）、0.03 kg 勺（cp = 500 J/kg/K）、环境 20°C、导热 2 W/K。不加勺 300 s 后 59.422°C；20°C 的勺加入后先混合到 89.009°C，再冷却到 59.182°C。勺子增加热容并提供少量导热路径。
ft-s6-p2 = 程序打印三个温度。勺子的主要作用是热容；搅拌与蒸发需要更大模型。
ft-s7-title = 7 · 完整程序
ft-s7-p1 = 下面的程序用 C、JNI、Rust 计算六个桌面模型。参考运行在 crates/mps-test/examples/forum_practicals_dump.rs。问题来自 Physics Stack Exchange 357（家用光速）、191189（激光笔波长）、121879（硬币声）、267208（金属丝/耦合振动）、562305（乒乓与水杯）与 5265（咖啡加勺）。
ft-s7-p2 = 这些是公式层参考计算；不使用刚体求解器。
ft-s8-title = 8 · 边界
ft-s8-p1 = 光速模型假设角速度已知且偏转角小。光栅是理想光栅，激光笔波长是假设值。硬币例子故意缺少刚度与几何。耦合摆是线性的，弹跳与咖啡模型高度简化；论坛帖是定性起点，不是标定装置。

fm-tag = / 论坛实战 · 测量与数据
fm-title = 来自 Physics Stack Exchange 的测量实践：多重比较、加权平均、图像叠加与有效质量
fm-desc = 多重比较效应、加权平均、长曝光与图像叠加，以及回旋共振测有效质量。
fm-s1-title = 1 · 多重比较与避免自欺
fm-s1-p1 = 扫描 100 次时局部 p = 0.01 不是发现：全局概率 1−(1−0.01)^100 = 0.6340；1000 次为 0.99996。即使 5σ 局部涨落（p = 2.87e-7）扫描 100 次也变成 2.87e-5。盲分析、预注册与独立检查是实际对策。
fm-s1-p2 = 程序打印全局概率。论坛上关于避免自欺与下一代实验的讨论都强调同一点：试验因子是测量的一部分。
fm-s2-title = 2 · 合并重复测量
fm-s2-p1 = 三次测量 x = 10.00±0.05、10.10±0.10、9.95±0.03，逆方差权重 400、100、1111.1；加权平均 9.971724，不确定度 0.024914。权重是 1/σ²，合成方差是 1/Σw。
fm-s2-p2 = 程序打印加权平均与不确定度。方法假设独立高斯误差；相关系统误差要单独处理。
fm-s3-title = 3 · 长曝光与图像叠加
fm-s3-p1 = 100 s 曝光：背景 10 e-/s、暗电流 1 e-/s、读出噪声 5 e-，信号 1000 e-，SNR = 1000/√(1000+100+25) = 29.81。叠加 100 帧 1 s 图像信号相同，但读出噪声 √100×5 = 50 e-，SNR = 16.67。只有每帧读出噪声可忽略或需要剔除宇宙线时，叠加才占优。
fm-s3-p2 = 程序打印两个 SNR。比较是噪声预算练习，不是图像处理模拟。
fm-s4-title = 4 · 回旋共振测有效质量
fm-s4-p1 = B = 0.1 T 下 f = 41.8 GHz 的共振给出 m* = eB/(2πf) = 0.06697 m_e。回旋频率测带有效质量；同一共振也是半导体质量计量基础。
fm-s4-p2 = 程序打印 m*/m_e。真实样品还有朗道能级展宽、各向异性与多体修正。
fm-s5-title = 5 · 完整程序
fm-s5-p1 = 下面的程序用 C、JNI、Rust 计算多重比较概率、加权平均、两个图像 SNR 与有效质量。参考运行在 crates/mps-test/examples/forum_practicals_dump.rs。问题来自 Physics Stack Exchange 510579（避免自欺）、57317（合并不确定度）、306036（叠加与长曝光）与 241043（有效质量）。
fm-s5-p2 = 这些是公式层参考计算；不使用刚体求解器。
fm-s6-title = 6 · 边界
fm-s6-p1 = 多重比较公式假设独立试验；真实搜索的试验相关且有背景拟合。加权平均假设独立高斯误差。图像 SNR 用简单背景/暗电流/读出噪声预算。有效质量是单一各向同性回旋共振，不是完整能带拟合。

cf-tag = / 跨论坛实战 · 电子、化学与天文
cf-title = 跨论坛实验：四线电阻、跨阻放大、电解、月球分辨率与地球半径
cf-desc = 来自 Electronics、Chemistry、Astronomy 与 Physics Stack Exchange 的实战测量：开尔文四线、光二极管放大器、法拉第电解、望远镜分辨率与埃拉托色尼。
cf-s1-title = 1 · 四线开尔文电阻
cf-s1-p1 = R = 10 mΩ、I = 1 A 时真实取样电压 10.000 mV。引线总电阻 100 mΩ 的二线测量读到 110.0 mV，误差 11 倍；分离励磁与取样引线可消除引线压降，恢复 10 mΩ。
cf-s1-p2 = 程序打印真实电压与二线电压。四线法是毫欧分流器、接触与低温引线的标准方法。
cf-s2-title = 2 · 光二极管跨阻放大器
cf-s2-p1 = 1 μW 光功率、0.6 A/W 响应度给出 0.600 μA 光电流。1 MΩ 反馈电阻给出 0.600 V；反馈电容决定带宽：1 pF 时 159.2 kHz，10 pF 时 15.9 kHz。
cf-s2-p2 = 程序打印电流、输出与两个带宽。运放把二极管保持在虚地并将电流转为电压；电容稳定环路。
cf-s3-title = 3 · 法拉第电解
cf-s3-p1 = Cu²+ 还原 M = 63.55 g/mol、n = 2。1 A 通电 1 小时（3600 C）沉积 m = MIt/(nF) = 1.1856 g 铜。同电荷在 STP 产生 0.4181 L H2（n = 2）。
cf-s3-p2 = 程序打印铜质量与氢体积。法拉第定律把电荷转成物质的量；电流效率是实测与理论质量之比。
cf-s4-title = 4 · 月球有多少像素？
cf-s4-p1 = 月球视角 0.518° = 1864.8 角秒。每个分辨元 60 角秒时横跨 31.1 像素；30 角秒时 62.2 像素，这就是“60×60 像素”的来源。口径 D 的望远镜衍射极限约 1.22λ/D。
cf-s4-p2 = 程序打印月球角直径与两种像素数。像素数由人眼分辨率而非月球大小决定。
cf-s5-title = 5 · 用两个影子测地球半径
cf-s5-p1 = 两地相距 800 km、纬度差 7.2°，给出 R = d/θ = 6366.2 km。埃拉托色尼用同样的几何：亚历山大正午影子与塞恩太阳直射。
cf-s5-p2 = 程序打印半径。测量需要已知距离与仔细的角度；结果接近现代平均半径。
cf-s6-title = 6 · 完整程序
cf-s6-p1 = 下面的程序用 C、JNI、Rust 计算开尔文误差、跨阻带宽、电解产额、月球像素与地球半径。参考运行在 crates/mps-test/examples/cross_forum_dump.rs。问题：Electronics Stack Exchange 36086、510775；Chemistry Stack Exchange 24314、5922；Astronomy Stack Exchange 2398；Physics Stack Exchange 26427。
cf-s6-p2 = 这些是公式层参考计算；不使用刚体求解器。
cf-s7-title = 7 · 边界
cf-s7-p1 = 开尔文例子假设理想电流源与 100 mΩ 总引线电阻。跨阻忽略运放输入电流、二极管电容与噪声增益。电解假设 100% 电流效率。月球像素用单一角分辨率，忽略大气视宁。埃拉托色尼假设球形地球与已知南北距离。

cp-tag = / 跨论坛实战 · 物理测量
cp-title = 跨论坛物理：LED 普朗克常量、微波光速、共振管、杨氏模量与月球激光测距
cp-desc = 用光、微波、声音、弹性丝与月球做的家用/教学测量：把论坛问题变成标定的五种干净方法。
cp-s1-title = 1 · 用 LED 测普朗克常量
cp-s1-p1 = LED 在 V0 ≈ hc/(eλ) 附近导通。470、530、630 nm 的阈值 2.6380、2.3393、1.9680 V。V0 对 1/λ 拟合给出 hc/e = 1.239842e-6 V·m，反推 h = 6.626070e-34 J·s。
cp-s1-p2 = 程序打印三个阈值与拟合。真实 LED 的开启电压有分布；斜率比单点更稳健。
cp-s2-title = 2 · 用微波炉测光速
cp-s2-p1 = 2.45 GHz 微波炉 λ = c/f = 12.236 cm；驻波热点间距 λ/2 = 6.118 cm。测间距后用 c = 2fΔx 求光速。
cp-s2-p2 = 程序打印波长与热点间距。转盘与食物形状会模糊图样；巧克力或棉花糖阵列可显形。
cp-s3-title = 3 · 用共振管测声速
cp-s3-p1 = 440 Hz 音叉在闭管中于 L1 = λ/4 与 L2 = 3λ/4 共振。c = 343 m/s 时 λ = 0.7795 m、L1 = 0.1949 m、L2 = 0.5847 m、L2−L1 = 0.3898 m；c = 2f(L2−L1)。
cp-s3-p2 = 程序打印波长与两个共振长度。端修正同时移动两个长度，在差值中抵消。
cp-s4-title = 4 · 钢丝杨氏模量
cp-s4-p1 = 长 1 m、截面 1 mm² 的钢丝挂 1 kg（9.81 N），E = 200 GPa 时伸长 ΔL = FL/(AE) = 0.0490 mm。用千分尺或杠杆测伸长即可求 E。
cp-s4-p2 = 程序打印伸长量。钢丝要直，载荷低于弹性极限；细丝使测量可行。
cp-s5-title = 5 · 月球激光测距
cp-s5-p1 = 月球 384400 km 的往返时间 2D/c = 2.564 s。1 ns 定时对应 0.150 m 距离；1 mm 需要约 6.7 ps。阿波罗反射器使月球成为标定光学靶。
cp-s5-p2 = 程序打印往返时间与 1 ns 距离。测量需要脉冲激光、望远镜与飞行时间计数器。
cp-s6-title = 6 · 完整程序
cp-s6-p1 = 下面的程序用 C、JNI、Rust 计算 LED 拟合、微波波长、共振管长度、杨氏伸长与月球往返时间。参考运行在 crates/mps-test/examples/cross_forum_dump.rs。问题：Physics Stack Exchange 267208、632189（弹性）、121879（声音）、357（家用光速）与 Astronomy Stack Exchange 2398（月球）。
cp-s6-p2 = 这些是公式层参考计算；不使用刚体求解器。
cp-s7-title = 7 · 边界
cp-s7-p1 = LED 拟合用开启阈值，不是完整 I-V 模型。微波测量假设干净驻波与标称 2.45 GHz。共振管是无损闭管；杨氏模量是线性弹性钢丝；月球测距是单程几何飞行时间。
