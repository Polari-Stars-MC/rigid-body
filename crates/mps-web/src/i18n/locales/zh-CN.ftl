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
home-hero-desc = 基于 { $rapier } 的双精度 Rust 物理引擎：{ $ffi } 个 C ABI 函数与 { $jni } 个 JNI 方法，把世界、刚体、碰撞、查询与事件完整交给 JVM。内置 { $gravity } 种引力模型、{ $integrators } 种辛积分器、{ $modules } 个纯公式模块与 { $bodies } 个太阳系天体，由 { $tests } 项集成测试守护。
home-cta-quickstart = 快速入门
home-cta-api = API 参考

home-stat-tests = 集成测试
home-stat-formula-fns = 纯公式函数
home-stat-formula-modules = 公式模块
home-stat-celestial = 太阳系天体


home-mod-core-title = 核心引擎
home-mod-core-desc = World、刚体、碰撞体、关节、查询、控制器
home-mod-cosmos-title = 太空刚体演算
home-mod-cosmos-desc = CosmosWorld、Verlet 轨道积分、n-body 互引力、环境扰动
home-mod-physics-title = 物理系统
home-mod-physics-desc = 引力、地形、力注册表、事件系统、空气动力学、流体
home-mod-formula-title = 领域公式
home-mod-formula-desc = { $modules } 个纯公式模块 — 航天、天体物理、核物理、相对论、量子等。
home-mod-integration-title = 集成方案
home-mod-integration-desc = Arena 共享内存、JNI/FFM 绑定、Java 生态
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
quickstart-step1-desc = 安装 Rust 1.75+ 和 cargo。推荐用 rustup。
quickstart-step2-title = 克隆仓库
quickstart-step2-desc = git clone 后进入 rigid-body 目录。
quickstart-step3-title = 构建核心库
quickstart-step3-desc = cargo build --workspace 编译全部 crate。
quickstart-step4-title = 运行测试
quickstart-step4-desc = cargo test --workspace 执行 { $tests } 项集成测试。
quickstart-step5-title = 生成 C 头文件
quickstart-step5-desc = cargo build -p mps-core 触发 cbindgen 生成 rigid_body.h。

# ---- Architecture page ----
arch-tag = // MPS
arch-title = 架构概览
arch-desc = 自 Java 顶部到 Rapier 底部的 crate 分层与每帧数据流。
arch-stack-title = crate 堆栈
arch-stack-lead = 自顶向下：Java 绑定 → C ABI → mps-core → Rapier3D-f64。
arch-stack-diagram = Java 21 JNI / Java 25 FFM
  └─ Rust C ABI ({ $ffi } functions)
       ├─ mps-formula  — { $modules } 个纯公式模块
       ├─ mps-core     — 物理引擎 + Rapier 封装 (World、刚体、碰撞体、查询、事件)
       ├─ mps-cosmos   — 太空刚体 (独立世界, Verlet 轨道积分)
       ├─ mps-jni      — JNI 绑定 ({ $methods } 个方法, 含 cosmos batch)
       ├─ mps-ffm      — FFM 元数据
       └─ mps-test     — 集成测试 (含 cosmos)
arch-layers-title = 各层职责
arch-layer-formula-title = mps-formula
arch-layer-formula-desc = { $modules } 纯公式模块（航天 / 天体物理 / 核物理等）。无 WorldHandle 依赖，可独立调用。
arch-layer-core-title = mps-core
arch-layer-core-desc = Rapier3D-f64 封装 + 共享 Arena + C-ABI。World、刚体、碰撞体、关节、查询、力注册表、事件系统。
arch-layer-cosmos-title = mps-cosmos
arch-layer-cosmos-desc = CosmosWorld 独立物理域：Verlet 轨道积分 + n-body 互引力 + 环境扰动。不与 mps-core 共享 World。
arch-layer-jni-title = mps-jni
arch-layer-jni-desc = Java 21 JNI 全绑定，共 { $methods } 个方法（含 cosmos 批量 API）。
arch-layer-test-title = mps-test
arch-layer-test-desc = { $tests } 项集成测试，并作为模块镜像 crate 校验源码结构。
arch-layer-ffm-title = mps-ffm
arch-layer-ffm-desc = Java 25 Foreign Function & Memory API 元数据，逐步替代 JNI。
arch-flow-title = 每帧数据流
arch-flow-lead = 从 Java 帧渲染侧看 MPS 的 5 步循环：
arch-flow-step-1 = Java 端读取 DirectByteBuffer 中的 Arena 数据，更新刚体目标位置 / 力。
arch-flow-step-2 = 触发一次 world_step(world, dt) FFI 调用 — 跨边界的唯一同步点。
arch-flow-step-3 = mps-core 内部调度：ForceRegistry 聚合力 → Rapier 碰撞解算 → 方向约束求解 → 事件派发。
arch-flow-step-4 = Arena 布局就位：位置 / 速度 / 力累积器 SoA 更新被直接写回 DirectByteBuffer。
arch-flow-step-5 = Java 端零拷贝读取 Arena，渲染 / 物理抽取。事件通过 ring buffer 拉取。
arch-tenets-title = 设计准则
arch-tenet-zero-copy = 零拷贝：Java 与 Rust 通过共享内存 Arena 交换刚体状态，避免逐对象 JNI 读写。
arch-tenet-formula-pure = 公式层纯净：mps-formula 不依赖 WorldHandle 或 Rapier，可在任意上下文纯函数式调用。
arch-tenet-ffi-stable = C ABI 稳定：cbindgen 生成 rigid_body.h，所有破坏性变更必须更新 banner 版本号。
arch-build-title = 构建管线
arch-build-cbindgen = mps-core 构建时通过 build.rs 触发 cbindgen，将 pub C-ABI 类型/函数写入 rigid_body.h。
arch-build-xtask = xtask 自动统计 TEST_COUNT / JNI_METHOD_COUNT / CORE_FFI_COUNT，并刷新 mps-web/src/metrics.rs。

# ---- Gravity page ----
grav-tag = // mps-core
grav-title = 引力模型
grav-desc = mps-core 的引力栈是可插拔的 ForceLaw：每个模型通过 world_set_*_gravity 注册，支持从牛顿点质量、球谐（EGM2008）、椭球、带谐 J2–J6、四极张量，到多面体（Werner–Scheeres）与月球 Mascon（GRAIL）共 8 类。
grav-models-title = 模型目录
grav-models-lead = 共 5 类，按轨道高度和精度需求自动选择。
grav-col-name = 名称
grav-col-use = 适用场景
grav-col-cost = 复杂度
grav-row-newton = 深空巡航；两体近似
grav-row-sh = 低轨高精度；EGM2008 8×8 模型
grav-row-ellipsoid = 地球扁率近似；快速椭圆体引力
grav-row-zonal = J2 主项（扁率）到 J6 高阶带谐
grav-row-quad = 任意四极张量积分
grav-row-poly = 小行星 / 不规则天体表面（Werner–Scheeres）
grav-row-mascon = 月球低轨（GRAIL 12 块质量异常）
grav-bodies-title = 内置天体
grav-body-earth-title = 地球 EGM2008
grav-body-earth-desc = 8×8 球谐系数截断，Jason/CHAMP/GRACE 卫星轨道仿真级别。
grav-body-moon-title = 月球 LP165 + Mascon
grav-body-moon-desc = LP165 球谐 + 12 块 GRAIL Mascon 模型，防止低轨仿真坠毁。
grav-body-mars-title = 火星 Mars50c
grav-body-mars-desc = 50 阶球谐截止，含极区椭率与季节性 CO₂ 极冠近似。
grav-body-sun-title = 太阳点源
grav-body-sun-desc = JPL DE441 太阳引力参数 GM=1.32712440018e20 m³/s²， Crimea 全部行星摄动起源。
grav-auto-title = 自动模型选择
grav-auto-lead = 引擎依据当前轨道高度和参考半径自适应切换模型。
grav-auto-note = 低轨 (< 200 km) 用球谐 + Mascon；中轨用 J2-J6；高轨 / 深空切回点质量。
grav-api-title = C ABI
grav-api-desc = 引力相关函数均经 mps-core C-ABI 暴露：

# ---- Integrators page ----
int-tag = // mps-core
int-title = 辛积分器
int-desc = Leapfrog、Yoshida-4 与 Forest–Ruth 8 阶辛步进器，外加 Kahan 补偿变体，以及后牛顿修正 — 全部位于 mps-formula::integrators。
int-why-title = 为何用辛积分器
int-why-lead = 经典 RK4 在长时间轨道弧段会缓慢流失能量，轨道逐渐内旋。
int-why-body = 辛步进器保留哈密顿量结构：能量误差保持有界并振荡而非持续增长，因此万年级传播仍闭合。每个步进器都提供 _kahan 变体，将 f64 精度从约 15 位提升至约 30 位有效数字。
int-catalog-title = 积分器目录
int-col-name = 积分器
int-col-order = 阶数
int-col-notes = 备注
int-row-leapfrog = Kick-Drift-Kick；2 阶时间反转对称；轨道最常用。
int-row-yoshida4 = 4 阶分步对称（3 子步）；能量误差 ~O(dt⁴)。
int-row-forest-ruth = 8 阶 Forest–Ruth 类；深空高精度近似行星运动。
int-kahan-title = Kahan 误差补偿
int-kahan-lead = 全部辛积分器有 _kahan 变体，通过 Kahan 算法补偿 f64 截断。
int-kahan-li-1 = 标准版能量稳定在 15 位有效数字。
int-kahan-li-2 = Kahan 版提升到 30 位有效数字。
int-kahan-li-3 = 仅在需要 long double 精度相当时使用 — 性能差 ~2×。
int-kahan-note = Kahan 算法对所有求和步骤维护补偿项 c = (sum - t) - y。
int-pn-title = 后牛顿相对论修正
int-pn-lead = 在 GM 中心天体附近，相对论效应可观测。
int-pn-li-1pn = post_newtonian_1pn — 一阶后牛顿（Mercury 近日点）。
int-pn-li-2pn = post_newtonian_2pn — 二阶后牛顿（高偏心率轨道 Lense–Thirring）。
int-pn-li-full = post_newtonian_full — 全组合 PN 项。
int-adaptive-title = 自适应步长
int-adaptive-desc = adaptive_step_size + step_accepted 控制积分器步长：
int-diag-title = 数值诊断
int-diag-energy = 比能量 ε = v²/2 - GM/r — 应保持守恒。
int-diag-am = 比角动量 h = r × v — 辛积分器严格保持。
int-diag-kepler = keplerian_elements() 转六根数，监控半长轴漂移。

# ---- Formula page ----
form-tag = // mps-formula
form-title = 公式模块
form-desc = 独立纯 Rust crate：{ $modules } 个公式模块，覆盖航天到量子物理，零 Rapier / WorldHandle 依赖。
form-intro-pure = 全部公式位于独立 crate mps-formula — 纯 Rust 实现，不依赖 Rapier 或 WorldHandle。
form-mod-kepler = kepler.rs — 开普勒方程迭代解 / 六根数转换
form-mod-dynamics = dynamics.rs — 轨道动力学 / 双中心近似
form-mod-perturbation = perturbation.rs = 第三体摄动 / 大气阻力 / 太阳光压
form-mod-propulsion = propulsion.rs — 齐奥尔科夫斯基 / 推进剂预算
form-mod-rotation = rotation.rs — 刚体姿态动力学 / 四元数
form-mod-thermal = thermal.rs — 热平衡 / 太阳辐照
form-mod-debris = debris.rs — 碎片云演化 / 碰撞概率
form-mod-gnss = gnss.rs — GNSS 伪距 / 多频解算
form-mod-trajectory = trajectory.rs — Lambert 问题 / 转移轨道
form-mod-astrophysics = astrophysics.rs — 恒星结构 / 光度函数
form-mod-stellar = stellar.rs — 主序 / 赫罗图 / 演化轨迹
form-mod-galactic = galactic_dynamics.rs — 旋转曲线 / 密度波理论
form-mod-cosmology = cosmology.rs — FLRW 度规 / 哈勃流
form-mod-helio = heliophysics.rs — 太阳风 / 日冕参数
form-mod-high-energy = high_energy_astro.rs — 黑体辐射 / 同步辐射 / 逆 Compton
form-mod-celestial = celestial_data.rs — JPL DE441 10 天体精密参数
form-mod-planetary = planetary_science.rs — 行星内部结构 / 潮汐
form-mod-mechanics = material_mechanics.rs — 应力应变 / 屈服准则
form-mod-material = material_mechanics (子集) — 弹性张量 / 各向异性
form-mod-biomech = biomechanics.rs — 关节力矩 / 肌肉模型
form-mod-control = control_theory.rs — PID / LQR / 状态空间
form-mod-chaos = chaos.rs — Lorenz / Rössler 吸引子
form-mod-topology = topology.rs — 同伦 / 拓扑不变量
form-mod-softbody = softbody.rs — 软体 / 弹簧-质点
form-mod-relativity = relativity.rs — 洛伦兹变换 / 时间膨胀
form-mod-transmission = transmission.rs — 信号传输 / 链路预算
form-mod-quantum = quantum.rs — 薛定谔方程 / 哈密顿量 / 自旋
form-mod-em = electromagnetism.rs — 麦克斯韦方程 / 坡印廷矢量
form-mod-nuclear = nuclear.rs — 衰变 / 半衰期 / 反应截面
form-mod-fluid = fluid.rs — Navier–Stokes / Euler / Bernoulli
form-mod-plasma = plasma.rs — 等离子体频率 / 磁流体
form-mod-superfluidity = superfluidity.rs — 超流氦 / 二流体模型
form-mod-continuum = continuum.rs — 连续介质力学
form-mod-physchem-title = 物理 + 化学
form-mod-physchem = physchem.rs — 反应动力学 / 平衡常数
form-mod-thermo = thermodynamics.rs — 熵 / 焓 / 热机效率
form-mod-molecular = molecular.rs — 理想气体 / 分子动力学
form-mod-wave-optics = wave_optics.rs — 干涉 / 衍射 / 偏振
form-mod-acoustics = acoustics.rs — 声学 / 多普勒
form-mod-aero = aerodynamics.rs — 升力 / 阻力 / 翼型
form-support-title = 辅助模块
form-support-intro = mps-formula 内部几个共享原语，被 { $modules } 个模块复用：
form-call-title = 从 Java 调用
form-call-desc = 所有公式函数都经 C ABI 暴露，无 WorldHandle 依赖：

# ---- Voxel page ----
vox-tag = // mps-core
vox-title = 体素系统
vox-desc = 稠密体素栅格 → 碰撞体构建 → 多面体引力桥接，全部位于 mps-core。
vox-overview-title = 概览
vox-overview-lead = VoxelGrid + build_voxel_collider 提供从体素地图到仿真的端到端管线。
vox-overview-body = 适用于月球着陆器表面表示、不规则地形高程图，以及需要快速近场碰撞的环绕飞行仿真。
vox-grid-title = VoxelGrid 数据模型
vox-grid-desc = rapier::voxel::VoxelGrid<'a> 持有 cells / dims / origin / scale 引用：
vox-grid-li-1 = cells: 八位或十六位位密度图（0=空，非 0=固体）
vox-grid-li-2 = dims + origin + scale：世界坐标系尺寸 / 原点 / 米每体素
vox-grid-li-3 = 借用语义：网格不拥有 cells，可直接来自 mmap 或 Java ByteBuffer
vox-build-title = build_voxel_collider
vox-build-lead = 入口函数将栅格转换为 Rapier 碰撞体并送入 World。
vox-build-note = 内部走 MarchingCubes + 凸分解：约 1 m³ → 1 个 convex hull，性能 O(N log N)。
vox-terrain-title = 地形引力桥接
vox-terrain-desc = 体素栅格可直接喂入 rapier::terrain_gravity 多面体引力：
vox-terrain-li-direct = terrain_gravity_direct — 暴力 O(N²) 顶点求和，验证基准。
vox-terrain-li-fft = terrain_gravity_fft — 频域卷积 O(N log N)，大型栅格首选。
vox-terrain-li-poly = polyhedron_gravity — Werner–Scheeres 多面体引力，源码级别 API。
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
evt-desc = 碰撞事件与接触力事件，三种派发模式，C 回调 ABI — 基于无锁 SPSC ring buffer。
evt-types-title = 事件类型
evt-types-lead = world_step 发出两类物理事件记录，经事件 ring 取出。
evt-col-type = 类型
evt-col-fields = 字段
evt-row-collision = started, collider1, collider2, sensor, removed
evt-row-contact = collider1, collider2, total_force, max_force_direction, max_force_magnitude
evt-modes-title = 派发模式
evt-mode-poll-title = 轮询
evt-mode-poll-desc = 事件压入后台 Vec，应用层主动 drain / 查询。
evt-mode-callback-title = 回调
evt-mode-callback-desc = 直接调度 unsafe extern "C" 回调，实时但要在回调内避免重 Rust 调用。
evt-mode-both-title = 两者
evt-mode-both-desc = 同时压入队列并触发回调，用于测试和热回放。
evt-ring-title = 环形缓冲
evt-ring-desc = 高频路径使用 SPSC EventRing<T>，无锁单生产者 / 单消费者。
evt-ring-li-1 = MAX_EVENT_RECORDS = 16 384 — 单 ring 上限。
evt-ring-li-2 = 生产者：world_step 内的 Rapier 回调线程。
evt-ring-li-3 = 消费者：Java 渲染帧线程，drain() 返回最新 N 条。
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
arena-why-lead = 经典 JNI 的每体 get/setField 在 1000 个体场景下吃掉每帧 10 ms+。
arena-why-body = 共享 Arena 把刚体 SoA 数据排布进一段直接字节缓冲区，Java 端在读写时不穿越 Rust 边界。每帧只发生一次 world_step FFI 调用。
arena-layout-title = 内存布局
arena-layout-desc = rapier::shared_arena 头部 + SoA 槽位数组 + 复用环。
arena-mods-title = 子模块
arena-mod-header = header.rs — magic / version / 容量校验。
arena-mod-layout = layout.rs — BodySlot 字段偏移常量。
arena-mod-ring = ring.rs — SPSC 事件环复用。
arena-mod-holes = holes.rs — 已删除槽位的 O(1) 回收。
arena-flow-title = 每帧协议
arena-flow-step-1 = Java 端：arena_write_* 写入本帧的目标位置 / 力 / 力矩。
arena-flow-step-2 = 单次 world_step(world, dt) FFI 触发仿真。
arena-flow-step-3 = arena_read_* 直接从 DirectByteBuffer 读取更新后的位置 / 速度。
arena-flow-note = 全程无 GetFieldID / CallObjectMethod；JNI 引用表为空，因此无 GC 风险。
arena-java-title = Java 侧示例
arena-java-desc = DirectByteBuffer + JNI 是 Java 21 的常规组合：

# ---- Cosmos page ----
cosmos-tag = // mps-cosmos
cosmos-title = 太空刚体演算
cosmos-desc = CosmosWorld — 独立的轨道尺度物理域，不与 mps-core 的 Rapier World 共享。
cosmos-what-title = 什么是 Cosmos
cosmos-what-lead = mps-cosmos 提供一个不共享 World 的轨道物理域。
cosmos-what-body = 与 mps-core 的 Rapier 步进不同，CosmosWorld 使用 Verlet 积分（verlet_step）与两两 n-body 互引力（n_body_acceleration_reduce），并配有 SIMD 远场单极路径（far_field_monopole_simd）应对大数量级。它专为长期轨道演化而生，无需刚体接触解算。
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
cosmos-nbody-lead = 每个 CosmosWorld 帧对全部天体两两求 GM·m/r²，O(N²)。
cosmos-nbody-note = N≤20 时直接两两法比 BH 树更快；这正是太阳系级仿真的规模。
cosmos-bodies-title = 天体目录 ({ $count })
cosmos-bodies-desc = JPL DE441 提供 10 个主要天体的 GM、轨道根数、相位，初始化时灌入 CosmosWorld。
cosmos-class-world-title = World 与天体
cosmos-class-world-desc = world.rs / bodies.rs — CosmosWorld、中心体 + 太阳、10 天体 DE441 目录，以及批量插入（cosmos_world_add_n_body）。
cosmos-class-gravity-title = 引力
cosmos-class-gravity-desc = gravity.rs — 牛顿点质量与两两 n-body 互引力（n_body_acceleration_reduce），并配 SIMD 远场单极路径（far_field_monopole_simd）。
cosmos-class-integrator-title = 积分器
cosmos-class-integrator-desc = integrator.rs — verlet_step、n-body 加速度归约，以及高阶 + Kahan 补偿步进（advance_highorder_kahan）用于长弧段。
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
batch-merge-lead = 管理器按材质、碰撞组、传感器标志、父刚体分组，同组静态形状合并为 compound。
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
jni-desc = mps-jni 经 jni!/jni_e_c! 宏导出 { $methods } 个方法到 org.polaris2023.mps.rapier.RapierNative。
jni-codegen-title = 宏代码生成
jni-codegen-lead = 三套声明式宏把 Rust 闭包自动包成 JNI export_named 符号，类型表在 @ty / @default 内集中维护。
jni-codegen-body = jni! 用于不需要 JNIEnv 的普通方法；jni_e_c! 给需要 env / class 的回调安装类方法补充两个类型条目；jni_space! 是形状与 jni! 完全相同的 cosmos 入口。扩展出来的类型表都与 jni! 的保持同步。
jni-codegen-note = 宏体把 closure 用 catch_unwind(AssertUnwindSafe) 包住，导出失败时回落到 @default 而不是让 JVM 进程崩。
jni-panic-title = panic 隔离
jni-panic-lead = 任何 Rust 端 panic 都被 catch_unwind 兜成 ERR_INTERNAL，并返回该返回类型的零值。
jni-panic-body = JVM 进程一旦 abort 几乎不可恢复，故每个 export fn 内嵌 panic 兜底；副作用是脏状态——调用方应把可疑调用夹在 world_step 之间并检查 last_error_code()。
jni-mangle-title = 符号重整（symbol mangling）
jni-mangle-desc = export_name 必须与 Java 类 FQN 严格对齐：'.' 转下划线，标识符内的 '_' 转成 '_1'。
jni-col-class = Java 类
jni-col-symbol = 导出符号前缀
jni-mangle-note = 库名是 mps（mps-jni 的 [lib] 名），整名无下划线、无需 _1；_1 转义只作用于类 FQN 包名里的下划线（如 cn_1grass_1block）。漏写会导致 System.load 成功但 dlsym 失败 → UnsatisfiedLinkError。
jni-groups-title = API 分组（{ $ffi } 个 extern C 入口）
jni-group-abi-title = ABI / 版本
jni-group-abi-desc = abiVersion / abiSupportsFfm / abiSupportsJni / last_error_code / last_error_message / clear。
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
jni-group-arena-desc = arenaAsDirectByteBuffer / arena_read_double / arena_write_double —— 绕过 JNI 往返读写物理状态。
jni-group-cosmos-title = cosmos_*
jni-group-cosmos-desc = CosmosWorld 创建 / 天体注册 / n-body 互引力 / Verlet 推进 / step_n 批量。
jni-group-spaceflight-title = spaceflight_*
jni-group-spaceflight-desc = 轨道摄动 / 比冲 / 推进剂预算 / 出加速结果到 native 缓冲（out_accel）。
jni-group-disaster-title = disaster_*
jni-group-disaster-desc = disaster_add_typhoon / disaster_add_tornado / disaster_add_hail / disaster_apply_forces：台风、龙卷风、冰雹场驱动刚体。
jni-group-volcano-title = volcano_*
jni-group-volcano-desc = volcano_add / volcano_apply：火山烟柱流场、火山弹弹射与刚体加热/渐进熔化。
jni-handle-title = 句柄打包
jni-handle-lead = RigidBodyHandle 折成单个 jlong：高 32 位存 index，低 32 位存 generation，对应 Rapier 的 into_raw_parts() 顺序。
jni-handle-note = 不拆成两个 jint 是为了与 RigidBodyHandleRaw 的 ABI（单 u64）对齐，避免 JNI 端两次读之间的 generation race。
jni-arena-title = 零拷贝 Arena 桥
jni-arena-lead = arenaAsDirectByteBuffer 用 NewDirectByteBuffer（Java 1.4 起的标准 JNI API）把原生 Arena 内存直接暴露成 java.nio.ByteBuffer。
jni-arena-body = Java 侧纯用 DoubleBuffer 读写，不再走 JNI upcall；per-frame 的 native→jdoubleArray 复制消失，热路径里几乎看不见 JNI 调度。
jni-deploy-title = 部署
jni-deploy-lib = cargo build --release -p mps-jni 产物 mps.dll 放进 src/main/resources/natives/。
jni-deploy-load = Java 端按架构 System.load("mps")，缺失时 UnsatisfiedLinkError 会带出错的符号名。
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
replay-row-magic = 帧头。magic 槽承载 0x4d50534452303131（"MPSDR01"）的 f64 位型——解码前先校验。
replay-row-body-count = 本帧体数（fixed + dynamic 全量快照）。
replay-row-dt = 帧步长（秒）——捕获时的 step dt。
replay-row-handle = 打包 RigidBodyHandleRaw u64（与 worldBodySnapshot 同一打包：高 32 = index，低 32 = generation）。
replay-row-lanes = 每体 13 个 f64：0 = x、1 = y、2 = z、3..7 = 四元数 (i,j,k,w)、7..10 = 线速度、10..13 = 角速度——与 worldBodySnapshot 相同的 13-lane 布局，权威 lane 表见 rigid_body.h 的 BodySnapshot 文档。
replay-blob-note = blob 为小端原生序；用 ByteOrder.nativeOrder() 的 DoubleBuffer 读取。录制期间也可用 debugRecordingFrame 逐帧读（布局不含开头 frame_count/dropped 两槽）。
replay-java-title = 最小 Java 回放循环
replay-java-lead = 零新依赖：Unsafe.allocateMemory 存 blob、DoubleBuffer 解码、任意 Canvas/BufferedImage 渲染器做固定轴正交投影。
replay-java-note = 示例只保留渲染所需的位姿；需要运动矢量或轨迹线时保留速度 lane。handle 跨帧稳定，实体颜色/标签在整个录制期间保持一致。
replay-recenter-title = 浮动原点交互
replay-recenter-lead = 长距航线 recenter 会把所有体平移同一偏移；录制帧坐标恰好跳变一次。
replay-recenter-note = 以 pivot 相对坐标渲染，跳变在画面上不可见。cosmosWorldRecenter 必须在两次 step 之间调用，绝不能在 step 中途。
replay-viz-title = 轨迹查看器
replay-viz-lead = 下图是内置双帧样例在渲染期解码出的每体 XZ 俯视轨迹（每条 handle 一条折线，圆点 = 起点，圆环 = 终点）。
replay-viz-hint = Rust 解码器同时接受 MPSDR01（v1）与 MPSDR02（v2 含事件段）帧；内置样例末尾带 1 个 collision-start 事件，图中以角标显示。
replay-viz-note = 这张静态图来自内置样例。要检查真实导出，请把 blob 粘贴到下方的浏览器内解码器，无需服务器。
replay-events-title = v2 事件段
replay-events-lead = 碰撞开始/结束与接触力事件可以录进帧尾。start 之后调用 debugRecordingEnableEvents 开启；之后的帧带 MPSDR02 magic 与事件段。
replay-events-note = 设计上向后兼容：magic 槽标识版本，v1 查看器停在 body 表尾，v2 查看器对 MPSDR01 帧跳过事件段。kind：1 = 碰撞开始、2 = 碰撞结束、3 = 接触力（每事件 5 个 f64 槽）。
replay-auto-title = 自动 recenter
replay-auto-lead = 不用在 Java 侧自己判断时机：每帧 step 后调一次 cosmosWorldAutoRecenter，距原点超过阈值才以 pivot 刚体为参考重定位。
replay-auto-note = 返回 1 = 本次真的平移了（offset 已写入），0 = 未触发。非法 threshold（<= 0、NaN）报 ERR_INVALID_ARGUMENT；pivot 不存在是静默 no-op。
replay-decoder-title = 在浏览器内解码 blob
replay-decoder-lead = 把导出 blob 的 Base64 粘贴到下面，本页用 atob + DataView 在本地解码。数据不会上传：站点是静态导出，没有后端。
replay-input-label = Base64 blob（空白与换行会被忽略）
replay-input-placeholder = 粘贴 Base64，然后点解码（Ctrl+Enter）。
replay-decode-action = 解码
replay-decode-idle = 等待粘贴 blob。
replay-decode-ok = 解码完成。
replay-decoder-note = 渲染前会校验 magic、frame_count、body_count、dt 以及每体 13 个 lane；非法 blob 只报第一个错误，不显示半截数据。槽位布局与上方 Java 示例读取的完全一致。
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
ffm-what-lead = mps-ffm 是个三函数的轻 crate：只把 ABI 版本号与两端能力位暴露出去，提供运行时协商。
ffm-what-body = 真正的 rigid_body.h 入口仍由 Java 端用 Linker.downcallHandle 直接 down-call；crates/mps-ffm 不复制任何方法签名。它的职责是让 Java 在加载 .dll/.so 的第一时间拿到 abi_version() 并判断是否支持 FFM / JNI 走哪条路径。
ffm-surface-title = ABI 表面
ffm-surface-lead = 三个 #[unsafe(no_mangle)] extern C 函数，#[repr(C)] Bool 为返回值。
ffm-surface-note = 不调用世界的纯 ABI 探测；Java 端 Linker 直接 downcall 这三个然后再切到对应的 world_create / world_step 等。
ffm-vs-title = JNI vs FFM 对比
ffm-col-feature = 特性
ffm-row-min-java = 最低 Java
ffm-row-binding = 绑定方式
ffm-row-jni-bind = Java 端 native 方法 + javah 生成头文件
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
ffm-header-cbindgen = cbindgen 生成的 rigid_body.h 5400+ 行，它是两单一的事实依据。
ffm-header-structs = Vec3 / Quat / ShapeDesc / 事件记录等全部 #[repr(C)] 平铺，Java MemoryLayout 计算偏移。
ffm-header-load = Linker + SymbolLookup.loaderLookup() 加载 mps，没有 JNIEnv 依赖。
ffm-header-note = cbindgen 改了任何字段，Java 端的 layout 描述必须同步更新；abi_version() 是版本守门人。
ffm-alloc-title = 分配策略
ffm-alloc-segment-title = MemorySegment
ffm-alloc-segment-desc = 每次调用临时申请一个 segment，arena 分配器统一关闭，生命周期明确。
ffm-alloc-arena-title = 共享 Arena
ffm-alloc-arena-desc = 大量状态读写走 mps-core 的 Arena，Java 直接拿到 DirectByteBuffer 封装，零拷贝。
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
api-prefix-note = 合计与 CORE_FFI_COUNT 一致；未列出前缀（aero_ / fluid_ / trajectory_ / anvilkit_ / cosmos_ / molecular_ / events / force law）走各域小节。
api-handles-title = 常用句柄类型
api-col-type = 类型
api-col-scope = 作用域
api-handle-world = 物理世界，生命周期由 cargo 创建到 world_destroy。
api-handle-rigid = 刚体索引+代，u64 打包，跨调用复用。
api-handle-collider = 碰撞体索引+代，与 parent rigid body 可能解绑。
api-handle-rb-build = builder 链，insert_with_parent 后所有权转移成功。
api-handle-col-build = 碰撞体 builder，build_insert 后所有权转移给 world。
api-handle-joint = 关节 builder，world_add_impulse_joint 成功后失效。
api-handle-rtree = 批量剔除 R 树，用于 collider/query 的 broadphase。
api-handle-crbtree = 关节 / 碰撞对的 C-side 红黑树，用于 O(log n) 查询。
api-handle-cc = 角色控制器句柄，封装 capsule scan + 接触解算。
api-records-title = 扁平记录类型
api-records-lead = 全部 #[repr(C)] 平铺，Java/JNI/FFM 三端兼容写入。
api-record-vec3 = Vec3 — 三轴 f64，按 x/y/z 顺序。
api-record-quat = Quat — (i, j, k, w) 四元数，builder 会转轴角。
api-record-aabb = AabbDesc — min/max + 用户标签，查询范围用。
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
api-stability-version = abi_version() 是强制谈判入口，运行时不匹配调用方主动 abort。
api-stability-redline = 公式模块只能暴露 crate-internal pub fn；只有 pub extern C fn 入 rigid_body.h。C ABI 的红线由 cargo build -p mps-core + git diff header 守护。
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
soft-overview-body = 每个软体拥有独立的重力场、休眠/唤醒状态,以及一组 XPBD 距离约束加 MassSpring 弹簧。求解器经 soft_body_configure_solver 按体切换 —— XPBD 用于刚性结构布料/肉体,MassSpring 用于弹性绳索/果冻。全部状态经 Arena 可读写,Java 以零逐对象 JNI 读取质点/四面体/三角/边。

soft-solver-title = 求解器
soft-solver-desc = 两套求解器共用同一质点缓冲;用 soft_body_configure_solver(world, id, solver, iterations, dt) 切换。
soft-solver-li-1 = XPBD —— 刚性柔度距离约束,逐约束设定 compliance 与压缩;配合四面体体积守恒实现不可压肉体。
soft-solver-li-2 = MassSpring —— 胡克弹簧(soft_body_add_spring),逐弹簧刚度;绳索、布料、凝胶便宜又稳定。
soft-solver-li-3 = 逐约束各向异性柔度(soft_body_set_distance_constraint_compliance)让一条边沿轴向抗拉伸不同,实现定向刚度。

soft-data-title = 数据模型
soft-data-desc = 软体是四个并行数组加两组约束;全部可由 Arena 读取。
soft-data-li-1 = 质点 —— soft_body_add_particle(pos, inv_mass, pinned);经 soft_body_read_particles 读取。
soft-data-li-2 = 四面体 —— soft_body_add_tetrahedron(a,b,c,d) 构体积网格;静止体积缓存用于守恒;经 soft_body_read_tetrahedra 读取。
soft-data-li-3 = 三角 —— soft_body_add_triangle(a,b,c) 构外壳;经 soft_body_read_triangles 读取。
soft-data-li-4 = 边 —— 弹簧与距离约束;经 soft_body_read_edges 读取。

soft-cap-title = 能力矩阵(Phase 0–21)
soft-cap-lead = 每张卡片对应工作区中一个真实的 soft_body_* FFI。Phase 22–25 另加一条零 fork 的 FFI 安全线(见下)。

soft-cap-01-title = 基础体与质点
soft-cap-01-desc = soft_body_create + soft_body_add_particle;自由或钉住的质点带独立 inv_mass。后续所有功能的地基。
soft-cap-02-title = 三角外壳
soft-cap-02-desc = soft_body_add_triangle 把 3 条结构边登记为距离约束;外壳驱动布料与表面接触。
soft-cap-03-title = 四面体体积网格
soft-cap-03-desc = soft_body_add_tetrahedron + soft_body_build_tetra_mesh 构不可压体积体;静止体积缓存用于体积守恒。
soft-cap-04-title = 弹簧(MassSpring)
soft-cap-04-desc = soft_body_add_spring + soft_body_set_spring_stiffness —— 胡克链接,用于绳索、布料、凝胶,刚度可调。
soft-cap-05-title = 距离约束
soft-cap-05-desc = soft_body_add_distance_constraint 带逐约束 compliance 与压缩;XPBD 结构骨架。
soft-cap-06-title = 布料与弯曲
soft-cap-06-desc = soft_body_add_bending 在三角壳之上加角度弯曲抗力,用于硬挺布料与可折叠表面。
soft-cap-07-title = 风力场
soft-cap-07-desc = soft_body_apply_wind + soft_body_clear_wind —— 用三角法线对外壳做气动阻力;标志位经 soft_body_apply_wind_flag。
soft-cap-08-title = 休眠诊断
soft-cap-08-desc = soft_body_is_sleeping / soft_body_sleep / soft_body_wake —— 持久岛屿休眠态让静止体退出求解。
soft-cap-09-title = 锚定刚体
soft-cap-09-desc = soft_body_attach_particle / soft_body_detach_particle 把质点绑到刚体(固定点、绳端、钉住的布角)。
soft-cap-10-title = 撕裂
soft-cap-10-desc = soft_body_set_tear_strain —— 距离约束应变超阈值即断裂,布料在载荷下撕裂。
soft-cap-11-title = 塑性
soft-cap-11-desc = soft_body_set_plasticity —— 约束保留一部分形变为永久偏移,软体凹陷并维持凹陷。
soft-cap-12-title = 充气
soft-cap-12-desc = soft_body_set_pressure —— 内部压力把四面体网格吹胀(气球、气囊、膀胱)。
soft-cap-13-title = 自碰撞
soft-cap-13-desc = soft_body_set_self_collision —— 质点在半径内互斥;防止折叠体穿透自身。
soft-cap-14-title = 软软碰撞
soft-cap-14-desc = soft_body_set_cross_collision —— 两个软体互相解算接触(堆叠、挤压、互压)。
soft-cap-15-title = 独立重力
soft-cap-15-desc = soft_body_set_gravity —— 每个体带自己的重力向量,与世界给刚体的重力解耦。
soft-cap-16-title = 体积守恒
soft-cap-16-desc = soft_body_set_volume_conservation + soft_body_total_volume —— XPBD 约束维持四面体总体积(不可压肉体、水球)。
soft-cap-17-title = 黏连
soft-cap-17-desc = soft_body_set_cohesion —— 捕获半径内近邻质点相互吸引(表面张力、黏滴、湿沙)。
soft-cap-18-title = 结构阻尼
soft-cap-18-desc = soft_body_set_damping —— 速度比例阻尼抑制抖动,让体趋于静止。
soft-cap-19-title = 各向异性柔度
soft-cap-19-desc = soft_body_set_distance_constraint_compliance —— 逐边定向柔度,用于硬经软纬布料与定向肉体。
soft-cap-20-title = 软软摩擦
soft-cap-20-desc = soft_body_set_self_collision_friction + soft_body_set_cross_collision_friction —— 自碰撞与跨体接触上的库伦切向阻尼(μ ∈ [0,1])。
soft-cap-21-title = 自适应四面体细分
soft-cap-21-desc = soft_body_subdivide_tetrahedra —— 最长边超阈值的四面体做重心 1→4 细分;子体积之和恰为父体积,体积守恒。
soft-cap-22-title = 读写 API
soft-cap-22-desc = soft_body_read_particles / _read_tetrahedra / _read_triangles / _read_edges + soft_body_get_particle —— 完整体状态经零拷贝 Arena 流动。

soft-p25-title = FFI 安全线(Phase 22–25)
soft-p25-lead = 六个纯 mps-core 增量 —— 每个都直接遍历 SoftBody 的 pub 字段,无一改动 rapier3d fork。暴露状态回读、克隆、二进制(反)序列化与直接速度写入,支撑存档/读档、回放、联网软体快照。
soft-p25-1-title = 接触力回读
soft-p25-1-desc = soft_body_read_contact_force —— 每个质点来自碰撞代理的合接触冲量,按击中哪个碰撞体拆分。只读诊断,用于抓握/挤压力。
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
soft-p25-map-note = 每个 C FFI 与 Java JNI 方法一一对应。八个都直接遍历 SoftBody 的 pub 字段,绝不改动 rapier3d fork。返回/守卫列给出成功类型与失败路径。
soft-p25-map-body = FFI                                      JNI                               ret / guard
  soft_body_read_contact_force        softBodyReadContactForce        u32 count / 坏 id -> 0
  soft_body_apply_particle_impulse     softBodyApplyParticleImpulse     bool / 钉住跳过,坏 id -> false
  soft_body_read_aabb                  softBodyReadAabb                 bool / 输出指针可 null
  soft_body_clone                      softBodyClone                    u32 新 id / 失败 -> u32::MAX
  soft_body_state_size                 softBodyStateSize                u32 字节数 / 失败 -> u32::MAX
  soft_body_save_state                 softBodySaveState                u32 写入数 / 缓冲过小 -> u32::MAX
  soft_body_restore_state              softBodyRestoreState             u32 新 id / 坏 magic -> u32::MAX
  soft_body_set_particle_velocity      softBodySetParticleVelocity      bool / 钉住|越界|坏 id -> false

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
cw-overview-lead = 一个 CosmosWorld 拥有自己的积分域:中心天体、太阳,以及天体编目。
cw-overview-body = 与 mps-core 不同,这里没有刚体接触求解器 —— CosmosWorld 仅靠重力 + 积分器推进天体。天体可逐个插入(cosmos_world_insert_body)或作为引力源插入(cosmos_world_insert_body_as_gravity_source),太阳/中心天体经 cosmos_world_set_sun_position / cosmos_world_set_central_body 配置。
cw-bodies-title = 天体编目
cw-bodies-desc = cosmos_world_add_celestial 从 JPL DE441 数据集注入天体(GM、根数、相位)。10 个主天体在初始化时登记,用户天体再叠加其上。
cw-batch-title = 批量插入
cw-batch-desc = cosmos_world_add_n_body 一次提交多个航天器状态,而非逐体;对应 cosmosWorldDynamicBodySnapshot 批量读回模式,适合追踪队列负载。
cw-ffi-title = C FFI 接口面
cw-ffi-desc = 世界层暴露 create / build / insert / step 生命周期。
cw-ffi-1 = cosmos_world_create / cosmos_world_destroy —— 拥有轨道世界。
cw-ffi-2 = cosmos_satellite_builder / cosmos_fixed_body_builder —— 航天器或固定(天体)体。
cw-ffi-3 = cosmos_builder_set_gravity_scale / _set_linear_damping / _set_angular_damping / _lock_translations —— 体参数。
cw-ffi-4 = cosmos_world_insert_body / cosmos_world_insert_body_as_gravity_source —— 加入世界。
cw-ffi-5 = cosmos_world_set_central_body / cosmos_world_set_sun_position / cosmos_world_set_perturbation —— 域配置。
cw-ffi-6 = cosmos_world_step / cosmos_world_step_n —— 推进一帧或 N 帧。
cg-tag = // mps-cosmos
cg-title = 重力与 n 体
cg-desc = 牛顿点质量重力、两两 n 体互引力,以及 SIMD 远场单极路径。
cg-overview-title = 概述
cg-overview-lead = 每一帧计算所有天体的 GM·m/r² —— CosmosWorld 的标志性特征。
cg-overview-body = gravity.rs 建模三种情形:单点质量加速度(point_mass_acceleration)、完整两两互和(n_body_acceleration / n_body_acceleration_reduce,O(N²)),以及 SIMD 远场单极近似(far_field_monopole_simd)用于高数量级。近/远场切换由 near_field_threshold、monopole、irregular 控制。
cg-fn-title = 函数
cg-fn-desc = gravity.rs 中的纯函数;天体在 step 中调用它们。
cg-fn-1 = point_mass_acceleration / celestial_acceleration —— 来自单个引力源的加速度。
cg-fn-2 = n_body_acceleration / n_body_acceleration_reduce —— 所有天体两两互引力。
cg-fn-3 = far_field_monopole_simd —— 远场 SIMD 单极求和。
cg-fn-4 = gm_from_mass —— 由质量经引力常数得 GM。
cg-fn-5 = monopole / irregular / near_field_threshold —— 切换近场与远场处理。
cg-ffi-title = 引力源 FFI
cg-ffi-desc = cosmos_world_insert_body_as_gravity_source 让一个体吸引其他体而不被积分;cosmos_hill_radius_for(轨道页)给出影响球半径。
ci-tag = // mps-cosmos
ci-title = 积分器
ci-desc = Verlet 步进,外加高阶与 Kahan 补偿步进器,用于长弧推进。
ci-overview-title = 概述
ci-overview-lead = CosmosWorld 默认用速度 Verlet 积分,另有高阶选项提升精度。
ci-overview-body = integrator.rs 以 verlet_step 为基线,explicit_highorder_step / advance_highorder 提供高阶精度。advance_highorder_kahan / explicit_highorder_kahan_step 加入 Kahan 求和补偿,使长时间弧段(数年仿真)不因浮点舍入漂移。total_acceleration 把重力 + 摄动合成一个向量;snapshot_source_positions 缓存引力源位置供远场使用。
ci-fn-title = 函数
ci-fn-desc = integrator.rs 中的步进器族。
ci-fn-1 = verlet_step —— 基线速度 Verlet 推进。
ci-fn-2 = explicit_highorder_step / advance_highorder —— 高阶积分。
ci-fn-3 = explicit_highorder_kahan_step / advance_highorder_kahan —— Kahan 补偿,长弧低漂移。
ci-fn-4 = total_acceleration —— 重力 + 摄动求和。
ci-fn-5 = snapshot_source_positions —— 缓存引力源位置供远场。
ci-toggle-title = 并行与 SIMD 开关
ci-toggle-desc = nb_parallel_enabled 将两两求和切到 rayon 并行路径;ff_simd_enabled 开启 SIMD 远场单极。两者在太阳系尺度默认开启。
co-tag = // mps-cosmos
co-title = 轨道与诊断
co-desc = 六根数转换、Hill 半径、平均运动、偏心率向量、Kozai 周期,以及状态快照。
co-overview-title = 概述
co-overview-lead = orbit.rs / orbit_diagnostics.rs 把状态向量与经典根数互转,并暴露监控漂移的诊断量。
co-overview-body = 六个开普勒根数经 orbit.rs 与笛卡尔坐标互转。orbit_diagnostics.rs 增加 mean_motion、mean_motion_ratio、eccentricity_vector,以及 kozai_period(Kozai–Lidov 周期)。cosmos_hill_radius_for 给出一个体的 Hill 影响球半径。状态快照(cosmos_world_dynamic_body_snapshot / _count)让 Java 读取每个体的位置/速度,无需逐体 JNI。
co-fn-title = 函数
co-fn-desc = 根数与诊断辅助函数。
co-fn-1 = 六根数 ↔ 笛卡尔互转(orbit.rs)。
co-fn-2 = cosmos_hill_radius_for —— 一个体的 Hill 球半径。
co-fn-3 = mean_motion / mean_motion_ratio —— 轨道角速率与共振比。
co-fn-4 = eccentricity_vector —— 轨道形状/朝向。
co-fn-5 = kozai_period —— Kozai–Lidov 振荡周期。
co-snap-title = 状态快照
co-snap-desc = cosmos_world_dynamic_body_snapshot_count + cosmos_world_dynamic_body_snapshot 经 Arena 批量导出每个动态体的状态,用于漂移监控与绘图。
cf-tag = // mps-cosmos
cf-title = 飞行与摄动
cf-desc = 双中心动力学、配平、纵向稳定性,以及环境摄动。
cf-dyn-title = 飞行动力学
cf-dyn-lead = flight/dynamics.rs —— 双中心近似、第三体摄动与阻力。
cf-dyn-desc = total_forces_and_moments 与 simulate_one_step 积分航天器状态;from_body / linvel_body 转换坐标系;flat_plate_area / default_airfoil 给出升力面尺寸。经 valid 校验输入。
cf-trim-title = 配平
cf-trim-desc = flight/trim.rs —— hover_target / level_flight_target 定义期望平衡;trim 求解对应操纵面。
cf-stab-title = 稳定性
cf-stab-desc = flight/stability.rs —— linearize 构建状态矩阵;longitudinal_modes / longitudinal_submatrix 暴露短周期/长周期模态;power_iteration 求主特征值。
cf-pert-title = 摄动
cf-pert-desc = perturbation/* —— 大气阻力与太阳光压作为力(复用 mps_formula::spaceflight),在每步前注入。
ca-tag = // mps-cosmos
ca-title = Arena 与 JNI
ca-desc = Cosmos 自带 SharedArena(COSMAREN)—— mps-core shared_arena 的轨道尺度孪生体。
ca-overview-title = 概述
ca-overview-lead = Java 经 DirectByteBuffer 读写天体状态,无需逐体 JNI 调用。
ca-overview-body = arena.rs 持有一个 seqlock 守护的体槽;ffi.rs 暴露地址与大小,Java 将其映射为 DirectByteBuffer。这镜像 mps-core 的 arena 桥,但按轨道天体尺寸定制。cosmos_world_get_shared_arena_address / _size 平行 worldGetArenaDirectByteBuffer。
ca-ffi-title = Arena FFI
ca-ffi-desc = 创建 / 销毁 / 查询共享 Arena。
ca-ffi-1 = cosmos_world_create_shared_arena / cosmos_world_destroy_shared_arena —— 拥有 Arena。
ca-ffi-2 = cosmos_world_get_shared_arena_address / cosmos_world_get_shared_arena_size —— 映射到 Java。
ca-ffi-3 = cosmos_world_dynamic_body_snapshot(_count) —— 经 Arena 批量天体状态。
ca-jni-title = JNI 批量 API
ca-jni-desc = mps-jni 暴露 cosmosWorld* 方法;批量状态读回经 cosmosWorldDynamicBodySnapshot / cosmosWorldDynamicBodySnapshotCount 走 Arena(无逐体 JNI)。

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
co-map-note = Hill 半径仅 FFI(内部诊断,world.rs -> orbit_diagnostics.rs);快照是 JNI 批量路径(ffi.rs + arena.rs 布局)。
co-map-body = FFI                                                   JNI  src
  cosmos_hill_radius_for  (仅 FFI)  world.rs -> orbit_diagnostics.rs
  cosmos_world_dynamic_body_snapshot        cosmosWorldDynamicBodySnapshot       ffi.rs + arena.rs
  cosmos_world_dynamic_body_snapshot_count  cosmosWorldDynamicBodySnapshotCount  ffi.rs + arena.rs
  # mean_motion / eccentricity_vector / kozai_period 为 orbit.rs / orbit_diagnostics.rs 纯函数,
  # 经快照 / Arena 读回。
cf-map-title = FFI <-> JNI  (src: 实现模块)
cf-map-note = flight/* 与 perturbation/* 仅计算;在 cosmosWorldStep 前注入,无独立 FFI/JNI。src 列标注其所在模块。
cf-map-body = 模块                         函数                                   src
  flight/dynamics   总力与力矩 total_forces_and_moments / simulate_one_step  flight/dynamics.rs
  flight/trim      trim(hover_target / level_flight_target)          flight/trim.rs
  flight/stability linearize / longitudinal_modes / power_iteration  flight/stability.rs
  perturbation     大气阻力 atmospheric_drag_force / 光压              perturbation/
  # 均在 cosmosWorldStep 前注入;结果经 cosmosWorldDynamicBodySnapshot 经 Arena(arena.rs)读回。
ca-map-title = FFI <-> JNI  (src: 实现模块)
ca-map-note = Arena 把地址/大小作为 DirectByteBuffer 暴露给 Java;快照是批量读回路径(arena.rs)。
ca-map-body = FFI                                              JNI                              src
  cosmos_world_create_shared_arena     cosmosWorldCreateSharedArena     world.rs -> arena.rs
  cosmos_world_destroy_shared_arena    cosmosWorldDestroySharedArena    world.rs -> arena.rs
  cosmos_world_get_shared_arena_address cosmosWorldGetSharedArenaAddress arena.rs
  cosmos_world_get_shared_arena_size     cosmosWorldGetSharedArenaSize     arena.rs
  cosmos_world_dynamic_body_snapshot        cosmosWorldDynamicBodySnapshot       ffi.rs + arena.rs
  cosmos_world_dynamic_body_snapshot_count  cosmosWorldDynamicBodySnapshotCount  ffi.rs + arena.rs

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
char-api-desc = 四个入口覆盖创建、步进、位置读回与销毁。
char-cap-title = 能力
char-cap-lead = 角色体开箱即得的能力。
char-cap-01-title = 防穿透移动
char-cap-01-desc = 基于 shape_cast 的解析使角色永远不会穿墙或穿地。
char-cap-02-title = 着地检测
char-cap-02-desc = character_body_move 返回 EffectiveCharacterMovement，含解析后的平移与 grounded 标志。
char-cap-03-title = 无自碰撞
char-cap-03-desc = 角色自身 collider 有意省略，使其形状投射不会打到自己。
char-cap-04-title = 可开关的推动
char-cap-04-desc = set_apply_impulses_to_dynamic_bodies 可关闭动量传递, 让角色穿过动力学刚体而不推开它们。
char-col-title = 碰撞回读与地形重力
char-col-lead = 查看角色撞到了什么，并加入基于坡度/地形的自由落体。
char-col-body = character_body_move 会把每次接触捕获进环形缓冲。用 collision_count + get_collision 读回（每条记录给出 collider 句柄、碰撞法线与剩余位移）。move_with_terrain 会把世界里注册的地形重力加速度叠加到期望位移上，让角色像在 Minecraft 地形碰撞体上一样顺坡下滑。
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
sensor-overview-body = 每步之后调用 sensor_zone_poll，经 broad-phase 查询管线将区域形状与所有世界 collider 求交。重叠的 collider 写入粘滞的 current 集合，区域标记为已触发。
sensor-api-title = C ABI
sensor-api-desc = 九个入口覆盖创建、轮询、接触枚举、位姿控制与销毁。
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
sensor-cap-04-desc = set_edge 把 is_triggered 切到边沿模式：仅在重叠首次出现的那次 poll 触发，之后保持 false，直到区域被清空并再次进入。
sensor-cap-05-desc = sensor_zone_consume 读后清除一次性边沿锁存(每次进入仅 TRUE 一次); sensor_zone_clear 重新布防。零 fork。
nav-vehicle-controller = 载具控制器
nav-force-queue = 力队列
veh-tag = 新增体类型
veh-title = 射线载具控制器
veh-desc = 用 rapier 的射线载具控制器驱动一个动态底盘刚体 - 悬挂、轮子、引擎力与转向。第五种体。
veh-overview-title = 概览
veh-overview-lead = 载具控制器拥有一个动态底盘刚体，外加 rapier 的 DynamicRayCastVehicleController。
veh-overview-body = 你用形状加平移创建底盘，添加轮子，然后每步以 dt 调用 vehicle_controller_update。控制器向地面投射轮子射线，将悬挂与牵引力作用到底盘。
veh-api-title = C ABI
veh-api-desc = 十一个入口覆盖创建、轮子配置、力或转向或刹车、步进、读回与销毁。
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
char-mc-01-desc = set_up 为非 Y 轴朝上世界旋转控制器；set_offset_absolute / set_offset_relative 在刚体坐标系内平移碰撞胶囊。
char-mc-02-title = 自动上台阶
char-mc-02-desc = set_autostep 开关爬楼梯/台阶，可配最大高度、最小宽度，include-dynamic 标志让角色也能登上移动平台。
char-mc-03-title = 贴地
char-mc-03-desc = set_snap_to_ground 在可配距离内把控制器吸附到斜坡与台阶，避免卡在竖直接缝处悬空。
char-mc-04-title = 坡度限制与滑动
char-mc-04-desc = set_slope_angles 夹住最大可爬角和最小滑动角；set_slide 让控制器沿爬不上去的坡滑下。is_grounded / is_on_ground / is_sliding_down_slope 读取上一帧运动结果。
char-mc-note = is_on_ground 是混合版 Minecraft 跳跃门：接地「或」停在斜坡上（translation.y >= 0）。is_grounded 跟踪 rapier 原始接地标志；做跳跃系统时两个都要读。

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
changelog-c5-desc = 全量 FFI↔JNI 审计闭合缺口：149 个 WorldHandle FFI 现已全部具备对应 JNI，含几何相交族（capsule / ssv / ellipsoid / prism / cylinder / spherical-shell / neural-bounds）。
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
force-queue-desc = 用于 Java 到 Rust 力施加的共享内存无锁队列 — 单生产者（Java），单消费者（world_step 中的 Rust）。热路径零 JNI 开销；力通过 DirectByteBuffer 支撑的环形缓冲流动。

force-queue-overview-title = 概览
force-queue-overview-lead = 力队列通过将所有力批量写入单个共享内存环形缓冲区，由 Java 写入、Rust 每帧消费一次，消除了逐力 JNI 调用。
force-queue-overview-body = Java 经 ForceQueue（JNI）或 ForceQueueFFM（FFM）分配队列，将 body_id + force[3]（+ 可选 torque[3]）写入槽位，置位 bitmap 位，推进 head。原生 world_step 调用一次 rigid_body_consume_force_queue，它消费 [tail, head)，把力施加给 Rapier 刚体，清除位，推进 tail。热路径零 JNI。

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
force-queue-jni-desc = ForceQueue.java 封装 DirectByteBuffer，用 VarHandle 做 head/bitmap 原子访问：

force-queue-ffm-title = Java 生产者（FFM / Java 25+）
force-queue-ffm-desc = ForceQueueFFM.java 用 MemorySegment + VarHandle 走相同协议，无需 JNIEnv：

force-queue-test-title = 集成测试
force-queue-test-desc = mps-test/src/rapier/force_queue_integration.rs 覆盖完整循环：

force-queue-perf-title = 性能要点
force-queue-perf-li-1 = 每帧单次 world_step 调用 — 力热路径零 JNI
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
recipes-note-1 = world_step 没有返回值：被拒的步进只看错误槽。mps-core 要求 0 < dt ≤ 1 s，mps-cosmos 是 0 < dt ≤ 10 s；cosmosWorldStep 成功返回毫秒数（不是 0），失败才是负数。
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
ex-s1-title = 2b. 超过一次映射的 arena（分段映射）
ex-s1-p1 = java.nio.ByteBuffer 用 int 做下标，所以单次映射永远不可能超过 2 GiB —— 这是 JDK 的性质，不是引擎的上限。需要更大的 arena 就是一个逻辑 arena 切成若干个 1 GiB 的段，宿主逐段映射。逻辑布局一点没动：header 偏移、槽位步长、命令协议全都保持不变；只要 arena 装得进一段，worldGetArenaDirectByteBuffer 拿到的仍然是整块。
ex-s1-p3 = 每个访问单元都完整地落在一段之内：切点只落在区域边界或该区域步长的整数倍上，因此 body 槽、命令槽、碰撞体槽、事件槽、handle 表项都不会被切成两半。worldGetArenaSegmentBodyBase / ..._BodyCapacity 直接把每段的 body 区间交给宿主，宿主不需要自己重算这套算术。header flags 的第 0 位（MPS_CORE_ARENA_FLAG_SEGMENTED）标记"需要多段映射"；MPS_CORE_ARENA_SEGMENT_BYTES（1 GiB）与 MPS_CORE_ARENA_MAX_SEGMENTS（1024）界定上限，各容量上限为 1e8 槽，MPS_CORE_MAX_ARENA_TOTAL_BYTES 也从 256 MiB 的硬顶变成 1 TiB 的总量。cosmos arena 完全对齐（cosmos_world_get_shared_arena_segment_* / cosmosWorldGetSharedArenaSegment*）。
ex-s2-title = 2c. 装的是哪种访问模式？（可选的 bundle 库）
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
ex-s3-title = 3. 太空侧：卫星绕地球飞一圈（Java / JNI）
ex-s3-p2 = 步进返回码有语义，而且成功不是 0：正数 = 这一步实际推进的毫秒数（dt = 1 s → 1000，dt = 10 s → 10000），-1 = 被拆成多个子步，-2 = dt 非有限，-3 = dt ≤ 0，-4 = dt 超过 10 s 硬上限，i32::MIN 是 panic 兜底哨兵（此时错误槽已经写了 ERR_INTERNAL）。所以判失败要写 r < 0，不要写 r != 0。
ex-s4-title = 4. 只要公式：Rust 侧离线算（mps-formula）
ex-s4-p1 = 公式层没有世界、没有 Rapier、没有 handle，可以当纯数值库用；非法输入返回 None / Err，不会悄悄给一个 NaN。
ex-s4-p3 = 同一批公式还有 163 个 extern "C" 入口，JVM 可以只装 mps-ffm 用 FFM 直接调，不经过世界 API；那几个入口的错误就从 mps-ffm 的错误槽读。
ex-s5-title = 5. 管线：先开关，再建体（Java）
ex-s5-p2 = 一旦某一步的权威数据超过预算，这一步会关掉管线并计数跳过——单步成本由配置封顶，而不是由场景决定。软体与粒子管线现在都有完整的 JNI 面（softPipeline*、fluid* / particlePipeline*），下面的实战项目就是用它做的。
ex-s6-title = 6. 查询：向下打射线找地面（并排除自己）
ex-s6-p1 = RayHit 是 48 字节的 repr(C)：collider@0（u64）、time_of_impact@8（f64）、normal@16（3×f64）、feature@40（u32）。滤波器里最常用的是"排除自己所在的刚体"，否则射线第一下就打在自己身上。
ex-s6-p3 = flags 是 rapier 的 QueryFilterFlags 位集（排固定体 / 运动学 / 动态体 / 传感器等），memberships/filter 是碰撞组，use_groups 关掉时两者被忽略。同一套滤波参数在 queryCastRay、queryCastShape、queryProjectPoint、queryIntersect* 上通用。
ex-s7-title = 7. 角色：第三人称可控角色（自动上台阶、贴地、受限坡度）
ex-s7-p1 = 角色体是第三种体类型，用密集 id 而不是 handle：characterBodyCreate 返回的 long 就是那个 id，后面所有调用都按 int id 传。
ex-s7-p3 = characterBodyMove 的返回值就是"当前是否接地"，出参里带本次实际位移和是否正在沿坡下滑。角色移动不走 solver：需要推动别的刚体时，再调 characterBodySolveImpulses(world, cid, dt, characterMass)。
ex-s8-title = 8. 载具：射线车（4 轮 + 悬挂 + 发动机）
ex-s8-p2 = vehicleControllerUpdate 只负责把力注入世界，真正的积分还是 worldStep。这套车是射线车：轮子靠向下打射线找地面，所以需要真实重力（不能 gravity_scale = 0）和真实地形碰撞体，空中会走静态载荷回退。
ex-s9-title = 9. 触发区：门口的一次性事件
ex-s9-p2 = 边沿模式 + consume 是唯一可靠的一次性用法：不消费的话同一次进入会在后续 poll 里继续可见。
ex-s10-title = 10. 破碎：Voronoi 预切块 + 接触力自动崩解
ex-s10-p2 = 触发模式：0 手动（fractureMeshBodyTrigger）、1 应力强度、2 Griffith 能量判据、3 疲劳（累计损伤到 1.0）。自动崩解会读接触力队列 —— 单消费者语义，读完即清空。
ex-s11-title = 11. 体素地形：byte[] 区块 → 静态碰撞体
ex-s11-p2 = byte[] 会按 size_x * size_y * size_z 做长度校验：短数组直接拒绝（ERR_INVALID_ARGUMENT），不会被越界走。软体要挖块用 softBodyVoxelDig，粒子和地形的联动用 softGranularLinkVoxelDig。
ex-s12-title = 12. 事件流：碰撞与接触力（环形缓冲批量取）
ex-s12-p2 = CollisionEventRecord 32 字节：started@0(u8)、collider1@8、collider2@16、sensor@24、removed@25。接触力事件是 80 字节一条，除了两个碰撞体还带合力、合力大小、最大力方向和最大力大小——做"砸坏了没有"这类判定就用它。门槛可以先在 colliderBuilderSetContactForceEventThreshold 里设好，别把每一帧的接触都灌到 Java 里。
ex-s13-title = 13. 存档与回放：录帧、导出、冷启动
ex-s13-p2 = cosmos_world_save / cosmos_world_load 是另一条路，而且语义是"成为那个世界"，不是合并：读档会清掉现有的帧图、体和引力源，句柄不会和旧世界混在一起。mps-core 这一侧只有内存快照（world_body_snapshot / world_dynamic_body_snapshot）加录帧回放，文件归档在 mps-cosmos。录帧适合做确定性复现，归档适合做关卡和任务存档。
ex-tag = / 实战示例
ex-title = 实战示例
ex-desc = 从 arena 分段与访问模式，到太空、公式、查询、角色、载具、破碎、体素、事件与存档：每节一段可运行代码。最小闭环与 arena 热循环在「实战配方」一章。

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
sol-s3-p4 = 对照理论值：月球相位一天 ≈ 13.2°（360°/27.3 d）；月球 Hill 球 ≈ 6.2e7 m（约轨道半径的六分之一，所以月球很稳）；而一颗 1 t 的 GEO 卫星 Hill 球只有 ~1.6 m——卫星靠的是测控，不是自身引力。地球绕太阳的 Hill 球则是熟知的 ≈1.5e9 m，和月球的差正好是质量比的立方根。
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
sol-s9-ol4-3 = "射日"在 ABI 上是一次世界重建：mps-cosmos 没有"删除天体"和"设置速度"的入口（已发布的 C ABI 只做加法）。所以九支箭的写法是：读出行星状态 → 销毁旧世界 → 用一颗太阳重建世界 → 把状态原样搬过去。状态连续、世界不连续，恰好就是神话里的那个断点。
sol-s9-ol4-4 = 射完之后行星立刻不服从：同一位置、同一速度，逃逸速度只有 sqrt(2GM/r) = 77 km/s，而它带着 172 km/s——超逃逸 2.24 倍。跑 5e4 s，半径从 4.488e10 m 涨到 4.557e10 m。
sol-s9-ol4-5 = 行星重新演化：把速度按比例降到新圆轨道速度 sqrt(GM/r) = 54 km/s（相当于拿走 69% 的动能，这就是"尘埃盘/第二箭"），同一半径上重新跑：半径只漂 1%，周期 2πr/v = 61 天——正好是原来的 √10 倍（19 × √10 ≈ 60）。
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
rkt-s1-p1 = 这是唯一一个实战测试而不是教学示范：一枚土星五号量级的三级火箭从赤道起飞，按固定俯仰程序 飞，两次分离，865 s 后必须稳稳待在 200 km 轨道上。全过程由真引擎积分 —— 地球带谐项、指数大气、 共享内存命令环都是 mps-cosmos 自己算的 —— 下面每个数字都由 crates/mps-test/src/cosmos/rocket.rs 每次运行断言，JNI 面由 crates/mps-test/src/jni/jni_rocket.rs 镜像验证。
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
rkt-s3-ol1-1 = 质量只能建体时设定。 rigid_body_builder_set_additional_mass 是唯一写入点，所以刚体在 燃烧中不可能"变轻"。取巧的办法不是假装：级内保持点火质量 m0，把推力按 m0/m(t) 缩放， 于是刚体真正感受到的加速度是 T/m(t) —— 正好是变质量解。唯一没被修正的是阻力（引擎按常数 m0 除），一级关机时最多低估 3.6 倍（837/2987 = 0.28），折合账本上约 48 m/s 的不确定性， 落在容差内，但写明而不藏。
rkt-s3-ol1-2 = 没有"删除天体"入口，所以一次分离 = *读状态、销毁世界、建下一级的世界、把状态搬过去* —— 和后羿那一课射掉太阳是同一招。三级就是三个世界，第三个留着滑行。
rkt-s3-ol1-3 = 也没有"加力"的 C 入口。 推力走共享内存 arena（CommandType 0 = AddForce），每步一条命令， 于是主循环看起来就是 arena 那个例子：写力、提交、步进、读回。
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
rkt-s5-p5 = 断言的是 ideal >= delivered >= required，以及那个残差：1 118.836 m/s 的转向缺口就是这张俯仰表 的代价 —— 说"真实火箭的余量花在转向而不是花在凑数字上"，这才是诚实的说法。
rkt-s6-title = 太空天气是一个开关，而且默认关着
rkt-s6-p1 = 大气默认是静态的：静日和太阳活动峰年的密度一样。cosmosWorldSetSpaceWeather(world, f107, f107Ref, alpha) 打开 F10.7 代理模型（密度 *= exp(alpha × (f10.7 − f10.7Ref))；只要纯函数的宿主可以直接用 space_solar_activity_density_correction）。取 alpha = 0.018 /sfu 时，70 → 200 sfu 会把密度乘上 10.38 —— 也就是 400 km 卫星的衰减会差一个量级，而同一个开关对 50 km 的阻力加速度用同样的倍数。 两条诚实的限度：单一 alpha 与高度无关（真实热层在 400 km 的响应远大于 120 km）；并且这个设置是 场景参数、不进存档 —— cosmosWorldSpaceWeatherOut 读回，restore 会清掉，存盘的世界回来时它是关的。 默认路径与上一版逐位相同：开关不动时，上面那组发射数字不会变。
rkt-s7-title = 这一课教六件事
rkt-s7-ol1-1 = 分离就是重建世界，因为已发布 ABI 只做加法、没有删除入口。接缝处状态连续，世界不连续。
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
spc-s1-p1 = 把前面几块拼成一个能跑的东西：一个 JVM 程序（DustLab.java）在每步十万条力的负载下推进 SPH 尘云 600 步，开 GPU 管线，并且每 20 帧对一条视线算一次散射光谱。三块能力全部走 JNI —— 粒子管线与 tyndall 光谱面就是这一轮补上的 JNI 镜像（fluid* / particlePipeline* / tyndall*，48 个入口，守卫测试在 crates/mps-test/src/jni/jni_pipeline_surface.rs）。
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
spc-s4-t3-r12c2 = 库加载了，但这个后端在这台机器上跑不起来（没驱动、没 CUDA 运行时）
spc-s4-p4 = GPU 现在是可加载的库，不是编译期开关：mps 自己一个图形栈都不链。mps-gpu 负责调度，默认先试 mps-cann（昇腾 NPU，3 个 f32 肢模拟 f64），再试 mps-vulkan（Vulkan 原生 f64）；库放在引擎同目录或由 MPS_GPU_LIB 指定，MPS_GPU_BACKEND 可以给候选排序（例如 vulkan,cann 让原生 GPU 优先）。放上库，这一步就能用设备；不放，每一步都留在 CPU 上并报 reason = 10 —— 同一个二进制，不用重编。设备没有 shaderFloat64 时报 reason = 5，因为契约 v2 不再接受 f32 设备。库放在别处的 JVM 用 gpuRegisterLibrary(path)（或 gpuRegisterLibraryBytes(bytes, name)）注册，gpuCopyBackendName 告诉你生效的是哪个。
spc-s4-p5 = latch 是单向的：fluidDisableGpu（单池）、worldDisableFluidGpu（整世界）、particlePipelineDisableGpuGlobally（进程级）、以及环境变量 RAPIER_GPU=off 任一触发后，再调 fluidSetGpuMode(world, fluid, 0) 会被 ERR_UNSUPPORTED 拒绝。软体管线是同一套语义：softPipelineSetGpuMode / softPipelineSetGpuThreshold，环境变量 RAPIER_SOFT_GPU。
spc-s4-p6 = CI 的 Linux runner 没有 adapter，所以 --all-features 只覆盖"无设备"分支：那边拿到 reason = 3（测试二进制旁边没放 GPU 库时是 10）是正常结论，不是回归。
spc-s5-title = 4. 主循环：力 + 步进 + 光谱
spc-s5-p2 = 顺序很关键：先 fluidStep 再算散射，否则读到的是上一帧的粒子。tyndallSourceAbiVersion() 当前是 2，换版本时先读它再决定参数；只要单次散射可以用 tyndallSpectralFromWorld，标量亮度用 tyndallInscatterFromWorld（加速版 tyndallInscatterFromWorldAccelerated 结果逐位一致）。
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
nav-examples = 实战示例
nav-group-tutorials = 实战教程
nav-tutorial-solar = 八个太阳系
nav-tutorial-rocket = 三级火箭
nav-tutorial-spectrum = 光谱台
