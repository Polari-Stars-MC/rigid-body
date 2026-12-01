#ifndef COSMOS_H
#define COSMOS_H

#pragma once

/* Generated with cbindgen:0.29.4 */

#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>

/**
 * Magic number identifying a valid cosmos arena: "COSMAREN".
 */
#define ARENA_MAGIC 4850186914974811470

/**
 * Current cosmos arena layout version — increment on any layout change.
 *
 * 头文件里经 cbindgen `[export] rename` 导出为 **`COSMOS_ARENA_VERSION`**：
 * 与 mps-core `rigid_body.h` 的同名宏（对端已改名 `MPS_ARENA_VERSION`）不再
 * 冲突，宿主可同时 include 两份头而不触发宏重定义。Rust 侧常量名保持
 * `ARENA_VERSION` 不变（mps-test 等既有引用方不受影响）。
 */
#define COSMOS_ARENA_VERSION 3

/**
 * Body slot stride (must match Java side exactly).
 *
 * v2（[ADR-0055]）在尾部加了 **星域区块索引**：48 字节（3 × 16 字节大端补码）+
 * `edge_exp`（`u32`）+ 对齐填充。96 → 160。
 *
 * v3（[ADR-0056]）再加 **宇宙域索引**：96 字节（3 × 32 字节大端补码）+ `edge_exp`。
 * 160 → 256。
 *
 * ```text
 *   0..8     handle (u64)
 *   8..80    pos3 / vel3 / angvel3（9 × f64）
 *  80..84    body_type (u32)
 *  84..88    sleeping (u32)
 *  88..96    user_data (u64)
 *  96..112   星域索引 x（i128，16 字节大端补码）
 * 112..128   星域索引 y
 * 128..144   星域索引 z
 * 144..148   sector edge_exp (u32)；u32::MAX = 该体不在任何星域区块内
 * 148..152   domain edge_exp (u32)；u32::MAX = 该体不在任何宇宙域内
 * 152..160   保留（对齐）
 * 160..192   宇宙域索引 x（BigInt 256 位，32 字节大端补码）
 * 192..224   宇宙域索引 y
 * 224..256   宇宙域索引 z
 * ```
 *
 * 两级索引都选**大端补码**：Java 侧 `new BigInteger(bytes)` 直接就能读，宿主不需要
 * 任何自定义解码。
 *
 * # 为什么域索引是 96 字节而不是可变长
 *
 * 域索引是 `BigInt`（无界），但 arena 槽必须定长。取舍与论证见
 * [`crate::domain`]：256 位覆盖 `±2^335 m`，比可观测宇宙大 74 个数量级；
 * 更宽的索引在建帧时就被拒了（[`crate::frames::FrameError::DomainIndexOutOfRange`]），
 * 所以到这一步一定能编码。
 *
 * # 为什么记「所属区块」而不只是「所在帧」
 *
 * 星域与域都是**区块**：一块空间的所有实体共用同一个格点索引。宿主按区块
 * 加载/卸载、按区块做 LOD 时，需要的正是「这个体属于哪一块」。一个体可能住在
 * 行星帧里（比星域深得多），所以这里记的是**最近的**同级祖先，不是它自己的帧。
 *
 * [ADR-0055]: ../../../docs/adr/0055-sector-lattice.md
 * [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md
 */
#define BODY_SLOT_STRIDE 256

/**
 * Command slot stride — 5 × u64 (cmd_type, body_index, a0, a1, a2).
 */
#define CMD_SLOT_STRIDE 40

/**
 * Header size in bytes.
 */
#define HEADER_SIZE 128

/**
 * Upper bounds for arena capacities — defense against absurd FFI requests.
 */
#define MAX_ARENA_BODIES 1000000

#define MAX_ARENA_COMMANDS 1000000

/**
 * Hard cap on the total arena allocation (256 MiB) — also the Java
 * `ByteBuffer.capacity()` 2 GiB ceiling.  Keep ≤ `i32::MAX`.
 */
#define MAX_ARENA_TOTAL_BYTES ((256 * 1024) * 1024)

#define OFF_BODY_COUNT 32

#define OFF_CMD_WRITE 44

#define OFF_BODY_SLOT_BASE HEADER_SIZE

/**
 * Header offset (u64) storing the command-ring base offset (dynamic: depends on
 * max_bodies).  Read this at map time instead of recomputing the layout.
 */
#define OFF_CMD_RING 96

/**
 * Body-slot offset of the sector-chunk index (48 bytes: 3 × 16 BE two's complement).
 */
#define OFF_BODY_SECTOR_INDEX 96

/**
 * Body-slot offset of `edge_exp` (`u32`); `u32::MAX` = not inside any sector chunk.
 */
#define OFF_BODY_SECTOR_EDGE_EXP 144

/**
 * Sentinel for [`OFF_BODY_SECTOR_EDGE_EXP`]: the body is not inside any sector chunk.
 */
#define SECTOR_EDGE_EXP_NONE UINT32_MAX

/**
 * Body-slot offset of the universe-domain index (96 bytes: 3 × 32 BE two's complement).
 */
#define OFF_BODY_DOMAIN_INDEX 160

/**
 * Body-slot offset of the domain `edge_exp` (`u32`); `u32::MAX` = no enclosing domain.
 */
#define OFF_BODY_DOMAIN_EDGE_EXP 148

/**
 * Sentinel for [`OFF_BODY_DOMAIN_EDGE_EXP`]: the body is not inside any universe domain.
 */
#define DOMAIN_EDGE_EXP_NONE UINT32_MAX

/**
 * 归档文件魔数（小端写为 `MPSD`）。
 */
#define DOMAIN_ARCHIVE_MAGIC 1146310733

/**
 * 归档格式版本。v2 起帧段带拓扑/层级/名字/星域元数据；v4 起时间戳改为 `i64` 微秒。
 */
#define DOMAIN_ARCHIVE_VERSION 4

#define ERR_OK 0

#define ERR_NULL_POINTER 1

#define ERR_INVALID_ARGUMENT 2

#define ERR_NOT_FOUND 3

#define ERR_CAPACITY 4

#define ERR_UNSUPPORTED 5

#define ERR_INTERNAL 6

/**
 * 帧作用域登记结果的码（[ADR-0050](../../../docs/adr/0050-frame-scoped-bodies.md)）。
 *
 * 与 `ERR_*`（`0..6`，通用 ABI 错误）分开编号：这组回答的是「**帧内动力学
 * 能不能用**」，宿主需要区分「参数不合法」与「这个模式/帧根本不支持」。
 *
 * 全部带 `COSMOS_FRAME_` 前缀再进 `cosmos.h`——`OK` / `UNKNOWN_FRAME` 这种
 * 通用名会污染宿主预处理器的命名空间（与 `ERR_*` 是 C 生态既有约定不同，
 * 这组是本仓库新加的）。
 */
#define COSMOS_FRAME_OK 0

/**
 * 帧不存在（跨图句柄 / 下标越界）。
 */
#define COSMOS_FRAME_UNKNOWN_FRAME 1001

/**
 * 该帧带姿态但本 crate 无法承载其动力学（当前只在帧图不自洽时出现）。
 *
 * [ADR-0051](../../../docs/adr/0051-rotating-frame-dynamics.md) 起转动帧**可以**
 * 承载动力学（科氏/离心已实现）；`1008` 才是新的「做不到」。
 */
#define COSMOS_FRAME_ROTATING 1002

/**
 * 当前积分模式不支持帧作用域（`RapierForce` / `*Kahan`）。
 */
#define COSMOS_FRAME_UNSUPPORTED_MODE 1003

/**
 * 坐标含 `N/`Inf`（含帧角速度非有限）。
 */
#define COSMOS_FRAME_NON_FINITE 1004

/**
 * 刚体句柄不存在，或该体不在帧作用域里。
 */
#define COSMOS_FRAME_UNKNOWN_BODY 1005

/**
 * 两帧不同根（没有公共坐标）。
 */
#define COSMOS_FRAME_DIFFERENT_ROOT 1006

/**
 * 帧链深度超过 `MAX_FRAME_DEPTH`。
 */
#define COSMOS_FRAME_DEPTH_EXCEEDED 1007

/**
 * 祖先帧也在转动：两级嵌套转动的伪力需要逐跳坐标变换，尚未实现。
 *
 * 近似（把各级角速度直接相加）在共轴时恰好正确、非共轴时静默算错，所以拒绝。
 */
#define COSMOS_FRAME_NESTED_ROTATION 1008

/**
 * 层级反序：子帧的 `FrameLevel` 没有严格深于父帧（ADR-0054）。
 *
 * 这种图数值上能换算，但会绕开应有的公共祖先，把跨尺度换算推回「两个 `1e26`
 * 相减」。拒在建图时，而不是等轨迹悄悄偏了才发现。
 */
#define COSMOS_FRAME_LEVEL_OUT_OF_ORDER 1009

/**
 * 星域格点索引超出 2^52：原点不再精确（ADR-0055）。
 *
 * 星域之外的空间该由星系帧直接承载，而不是硬塞进星域。
 */
#define COSMOS_FRAME_SECTOR_OUT_OF_RANGE 1010

/**
 * 宇宙域索引超出 256 位编码范围（ADR-0056）。
 *
 * `BigInt` 类型无界，但 arena 槽 / JNI `byte[]` / C 缓冲是定长 96 字节。超宽时
 * **拒绝**而不是截断——截断会静默把两个相距极远的域叠成一个。
 */
#define COSMOS_FRAME_DOMAIN_OUT_OF_RANGE 1011

/**
 * 宇宙域**文件存档**的 IO 错误（路径非法、目录不可写、归档缺失/损坏）。
 *
 * 与帧图错误分开：文件系统不是帧图的事，混进上面那组码会让宿主以为「坐标系
 * 不自洽」，而实际只是磁盘满了或路径写错。
 */
#define COSMOS_FRAME_ARCHIVE_IO 1012

/**
 * 存档路径被拒：不是**绝对**路径，或不是合法 UTF-8。
 *
 * 单独一个码是因为它属于**调用方写错**（与磁盘满/文件缺失这类环境问题不同），
 * 宿主应当把自己的 bug 和环境的偶发失败分开处理。
 */
#define COSMOS_FRAME_ARCHIVE_PATH 1013

/**
 * **世界级快照**的失败码：档案里的积分器序号/天体 id/体型不认识，或帧号与句柄
 * 对不上（[ADR-0058]）。
 *
 * 单独一个码：这些不是「磁盘坏了」，而是「档案与本程序的世界模型不同源」。
 * 宿主该提示用户升级而不是重试。
 *
 * [ADR-0058]: ../../../docs/adr/0058-world-snapshot.md
 */
#define COSMOS_FRAME_WORLD_INCOMPATIBLE 1014

/**
 * 标准层级序号（ADR-0054 / ADR-0056）：宇宙 0 → **宇宙域 1** → 星系 2 →
 * 星域 3 → 多星标定点 4 → 恒星 5 → 行星 6 → 卫星 7。
 *
 * `add_child` 只校验「子严格更深」。
 *
 * # v3 的破坏性变化
 *
 * 插入「宇宙域」一级后，原来的 1..6 全部 +1（星系 1→2 … 卫星 6→7）。所以
 * `mps-ffm::ABI_VERSION` 同步从 2 升到 3：宿主若按旧值硬编码层级号，必须重编。
 */
#define COSMOS_LEVEL_UNIVERSE 0

/**
 * 宇宙域（BigInt 格点，ADR-0056）。见 [`COSMOS_LEVEL_UNIVERSE`]。
 */
#define COSMOS_LEVEL_DOMAIN 1

/**
 * 见 [`COSMOS_LEVEL_UNIVERSE`]。
 */
#define COSMOS_LEVEL_GALAXY 2

/**
 * 见 [`COSMOS_LEVEL_UNIVERSE`]。
 */
#define COSMOS_LEVEL_SECTOR 3

/**
 * 多恒星标定点：若干恒星的公共质心（ADR-0054）。
 */
#define COSMOS_LEVEL_BARYCENTER 4

/**
 * 见 [`COSMOS_LEVEL_UNIVERSE`]。
 */
#define COSMOS_LEVEL_STAR 5

/**
 * 见 [`COSMOS_LEVEL_UNIVERSE`]。
 */
#define COSMOS_LEVEL_PLANET 6

/**
 * 见 [`COSMOS_LEVEL_UNIVERSE`]。
 */
#define COSMOS_LEVEL_SATELLITE 7

/**
 * v4 帧 magic（`MPSDR04`）：scope 段尾部 4 槽带**星域区块**元数据（ADR-0055）。
 *
 * 不认 v4 会让「场景里只要有区块帧」的真实录制**整段回放失败**——录制端按内容
 * 选版本，不是按调用方意愿。
 */
#define RECORDING_MAGIC_V4 5571044291959075889

/**
 * v5 帧 magic（`MPSDR05`）：帧尾追加**宇宙域**段。
 *
 * 为什么域索引单独一段而不是挤进 scope 槽：索引是 96 字节（3 × 32 字节补码），
 * 而 `SCOPE_SLOTS = 16` 是**已发布给宿主的 ABI 常量**，改它等于让所有宿主重编。
 * 独立段只让含域帧的录制变长。
 *
 * 为什么不用 `f64::from_bits` 打包：负索引补码以 `0xFF` 开头，位模式 `0xFFF8...`
 * 是 **NaN**，Java 的 `double` 往返可能把它 quiet 掉——索引会悄悄改变且不报错。
 * 所以索引按 32 位半肢存（每个 < `2^32`，`f64` 精确）。
 */
#define RECORDING_MAGIC_V5 5571044291959076145

/**
 * v5 宇宙域段每项槽数（与 `mps-core` 的 `DOMAIN_SLOTS` 一致）。
 *
 * `[0] frame+1, [1] edge_exp+1, [2] 有索引?, [3..27] 24×32 位半肢`。
 */
#define DOMAIN_SLOTS 27

/**
 * 一个注册到世界中的天体引力源。
 *
 * 硬上限：带谐展开最多 J2..J6 五项，存栈上即可，避免每子步每体每源 `vec!`。
 * P1.11 起在 `CelestialSource::new` 用作预过滤缓冲长度。
 */
#define MAX_ZONAL 5

/**
 * 默认近场阈值倍率：|d| ≤ 8·bounding_radius 时走质点求和。8 给到 r² 误差 ~1.5%
 * 的 monopole，足够典型的薄壳/扁平分布过渡到 monopole。
 */
#define NEAR_FIELD_FACTOR 8.0

/**
 * 近场 Plummer 软化 ε²（单位 m²）。默认 1 m 与旧硬截止半径一致——
 * r < ε 区域加速度连续衰减（取代旧「r<1 → ZERO」跳变），r ≥ ε 分支
 * 原始公式逐位不变（守「原方法不变」）。
 *
 * 需要不同尺度的宿主（小行星 vs 大行星）改引用此常量或走
 * [`point_mass_acceleration_with_softening`] 显式传参；MC 默认场景
 * 用 [`point_mass_acceleration`] 即可。
 */
#define NEAR_FIELD_SOFTENING_SQ 1.0

/**
 * 最大反射次数
 */
#define MAX_BOUNCES 3

/**
 * 每次反射能量保留比
 */
#define REFLECT_ATTENUATION 0.8

/**
 * 命中判定最小距离（m）
 */
#define HIT_EPS 1.0e-6

/**
 * 天文单位（m），写波速用的。
 */
#define AU 1.495978707e11

/**
 * 默认波速（m/s）：**100 AU/s**（比光速快得多，跨星系通讯不至于等十几分钟）。
 * 实际用的是 [`RadioWorld::set_wave_speed`] 设进去的值（Java 建完世界传），
 * 没设过才用这个默认值。决定波前什么时候到达某个天线。
 */
#define WAVE_SPEED (100.0 * AU)

/**
 * 背景噪声底（W）：波前强度掉到它以下就销毁。
 * 射程 = [`max_range`] = sqrt(能量 / 噪声底)：100 W 全向约 3.16e11 m（≈2.11 AU，
 * 按 100 AU/s 飞 21 ms）。
 */
#define NOISE_FLOOR 1.0e-21

/**
 * 灵敏度兜底下限（W）
 */
#define MIN_SENSITIVITY 1.0e-15

/**
 * **边长指数的上界**（edge = 2^exp，exp <= 1023）。
 *
 * 1023 是 f64 指数的最大值：再多一位 2^k 就变 inf，格点运算全成 NaN。
 *
 * 此前这个数字在 8 处硬编码（sector.rs / domain.rs / edit.rs / ffi.rs /
 * frame_replay.rs），任何一处改动都会让「哪些指数合法」出现两个答案。现在
 * 它们是同一个常量。
 */
#define MAX_EDGE_EXP 1023

/**
 * 每个索引分量在 FFI / JNI / arena 里占的字节数（16 字节大端补码）。
 */
#define SECTOR_COMPONENT_BYTES 16

/**
 * 一个完整索引（3 个分量）的字节数。
 */
#define SECTOR_INDEX_BYTES (3 * SECTOR_COMPONENT_BYTES)

/**
 * 补算（catch-up）的步数上限（[ADR-0057]）。
 *
 * 超长缺口会退化成大步长、精度下降：这条路径服务的是「离线补齐几小时/几天」，
 * 真正跨月跨年的传播应当走解析模型，而不是逐 dt 硬跑。
 *
 * [ADR-0057]: ../../../docs/adr/0057-universe-timestamp.md
 */
#define MAX_CATCH_UP_STEPS 4096

/**
 * 时间戳的分辨率：每秒多少**微秒**（[ADR-0057]）。
 *
 * 时间戳用 `i64` 而不是 `f64`：`f64` 在 `t ≈ 1e12 s`（约 3 万年）处的 ulp 已经有
 * `1.2e-4 s`，再往后连毫秒都表示不准——而时间戳是**档案的一部分**，它一旦丢精度，
 * 「这个域落后了多少」就永远算不清。整数刻度没有这个问题。
 *
 * 单位取微秒是两个约束的交点：`i64` 微秒覆盖约 ±292 000 年（宇宙尺度够用），
 * 而纳秒只有 ±292 年（一次银河系模拟的时长就能溢出）。
 *
 * [ADR-0057]: ../../../docs/adr/0057-universe-timestamp.md
 */
#define TIME_MICROS_PER_SEC 1000000

/**
 * 世界快照魔数（小端写为 `MPSW`）。
 */
#define WORLD_ARCHIVE_MAGIC 1465077837

/**
 * 世界快照格式版本。
 */
#define WORLD_ARCHIVE_VERSION 5

/**
 * 能读的最旧版本。
 *
 * 迁移策略：**新字段一律可缺省**，所以旧档能被新程序读（from_v1 只补默认值）。
 * 反过来不成立——旧程序读新档必须拒绝，因为缺字段无法补。
 */
#define WORLD_ARCHIVE_MIN_VERSION 1

/**
 * 反查天体数据的稳定 id（按 CelestialBody 的静态引用比对，找不到返回 0 = 太阳）。
 * celestial_id_of 的「不认识」哨兵（`0`..=9 都是合法 id）。
 */
#define CELESTIAL_ID_UNKNOWN UINT8_MAX

/**
 * Copper's temperature coefficient of resistance, per kelvin.
 */
#define RareEarthMotor_COPPER_TEMP_COEFF 3.93e-3

/**
 * 一个刚体**所属的两级区块**（星域 + 宇宙域），供 [`SharedArena::flush_all_bodies_with_chunks`]
 * 一次写进 body 槽。
 *
 * `sector` 是值（`i128` 便宜、`Copy`）；`domain` 是引用（`DomainEntry` 里是
 * `BigInt`，不能每体每步复制）。两者都是「最近的同级祖先」，`None` = 不在任何
 * 该级区块内。
 */
typedef struct ChunkRef ChunkRef;

/**
 * C ABI 不透明 builder 句柄（对应 `cosmos.h` 里的 `CosmosRigidBodyBuilder *`）。
 *
 * cbindgen 以 `parse_deps = true`（include `mps-formula`）运行，只为**本 crate
 * 内定义**的函数生成声明：此前 `extern "C"` 签名直接用 rapier 的
 * `RigidBodyBuilder`，头文件里就会出现没有任何 typedef 的裸 `RigidBodyBuilder *`，
 * `cosmos.h` 无法独立编译。本类型仿照 mps-core 的 `RigidBodyBuilderHandle`
 * （无 `repr` 属性 + 私有 `inner` 字段 → cbindgen 只发
 * `typedef struct CosmosRigidBodyBuilder CosmosRigidBodyBuilder;`）。
 *
 * 不加 `#[repr(transparent)]`（否则 cbindgen 会穿透单字段结构，把头文件里的
 * typedef 发成指向未定义 `RigidBodyBuilder` 的别名，`cosmos.h` 又不能独立
 * 编译）。单字段 repr(Rust) 结构与字段本身同大小/对齐（与 mps-core 的
 * `RigidBodyBuilderHandle` 同一先例）：JNI 侧（mps-jni）仍按
 * `Box<RigidBodyBuilder>` 分配 builder 并把裸指针当 jlong 传递，与 ffi 侧
 * `Box<CosmosRigidBodyBuilder>` 的裸指针布局一致、可安全互转——两条路径
 * 创建的 builder 句柄在 ABI 上仍然是同一份内存。
 */
typedef struct CosmosRigidBodyBuilder CosmosRigidBodyBuilder;

/**
 * 太空物理世界。所有公开 API 自行管理内部 `RigidBodySet` 等。
 *
 * 手写 `Clone`（而非 derive）因为 `PhysicsPipeline` 不实现 `Clone`——它是
 * 无状态的工作对象（每次 `step` 内部重建临时结构），克隆时用 `::new()`
 * 恢复即可。用途：场景快照/回滚（演练器 undo、Monte Carlo 多世界并行）。
 * 成本是深拷贝整个 body/collider set；超大规模场景应考虑 `Arc` 共享只读配置。
 */
typedef struct CosmosWorld CosmosWorld;

typedef struct Vec3 {
  double x;
  double y;
  double z;
} Vec3;















#ifdef __cplusplus
extern "C" {
#endif // __cplusplus

/**
 * 构造一个动态刚体 builder（质量 kg、初始位置/速度）。返回 `*mut` 给调用
 * 方；后续交给 `cosmos_world_insert_body` 插入。失败（panic）返回 null。
 */
struct CosmosRigidBodyBuilder *cosmos_satellite_builder(double mass,
                                                        double px,
                                                        double py,
                                                        double pz,
                                                        double vx,
                                                        double vy,
                                                        double vz,
                                                        double radius);

/**
 * 构造固定（静态）刚体 builder —— 适合做 n-body 引力源中心本体。
 */
struct CosmosRigidBodyBuilder *cosmos_fixed_body_builder(double px, double py, double pz);

void cosmos_builder_set_linear_damping(struct CosmosRigidBodyBuilder *builder, double value);

void cosmos_builder_set_angular_damping(struct CosmosRigidBodyBuilder *builder, double value);

void cosmos_builder_set_gravity_scale(struct CosmosRigidBodyBuilder *builder, double value);

/**
 * **激活**平移锁定（动态刚体不再平动，仅可转动）。`RigidBodyBuilder::lock_translations`
 * 是消费 self 的链式 API，所以这里在**原地**改写：`ptr::read` 取出值、消费它、
 * 再 `ptr::write` 写回同一块内存。
 *
 * 之前是 `Box::from_raw` → 变换 → `Box::into_raw(Box::new(..))` 并且丢掉新地址：
 * 旧内存被释放、`builder` 句柄变成悬垂指针，调用方下一次 set/insert 就是
 * use-after-free（分配器恰好复用同一地址时还会「看起来正常」）。
 */
void cosmos_builder_lock_translations(struct CosmosRigidBodyBuilder *builder);

/**
 * 显式释放一个**未插入**的 builder。插入 `cosmos_world_insert_body` 后所有权
 * 已转移，**不要**再调本函数（会 double-free）。null 是 no-op。
 */
void cosmos_builder_destroy(struct CosmosRigidBodyBuilder *builder);

/**
 * 创建一个 `CosmosWorld`。
 *
 * 参数：
 * - `dt`：积分步长（秒），合法范围 `0 < dt ≤ 30`；
 * - `solver_iterations`、`ccd_substeps`：rapier 求解器参数；
 * - `orbit_integration`：0 = `RapierForce`（默认），1 = `Verlet`，
 *   2 = `Yoshida4`，3 = `Yoshida4Kahan`，4 = `ForestRuth8`，5 = `ForestRuth8Kahan`；
 *   `6..=u32::MAX` 非法：返回 null（`ERR_INVALID_ARGUMENT`）——此前未识别的值
 *   会静默落到 1 阶 `RapierForce`，调用方以为选了高阶积子实际在走半隐式欧拉；
 * - `verlet_substeps`：Verlet 路径的内部子步数（≥1，仅 `Verlet` 模式生效）；
 * - `n：n-body 互引力软化平方项（m²），0 表示无软化。
 *
 * 失败（panic）返回 null。
 */
struct CosmosWorld *cosmos_world_create(double dt,
                                        uint32_t solver_iterations,
                                        uint32_t ccd_substeps,
                                        uint32_t orbit_integration,
                                        uint32_t verlet_substeps,
                                        double n_body_softening_sq);

/**
 * 销毁 `cosmos_world_create` 产出的世界。null 是 no-op。
 */
void cosmos_world_destroy(struct CosmosWorld *world);

/**
 * 设太阳位置（光压方向参考）。
 */
void cosmos_world_set_sun_position(struct CosmosWorld *world, struct Vec3 pos);

/**
 * 设/改 n-body 中心天体（按整数 id：0=Sun..9=Neptune）。`id < 0` 清除。
 * 返回 1 成功 / 0 失败（world 为 null）。
 */
uint8_t cosmos_world_set_central_body(struct CosmosWorld *world, int32_t id);

/**
 * 注册一个天体引力源。`celestial_id` 见 `cosmos_world_set_central_body`；
 * `max_sh_degree` 限制球谐展开最高阶（受 `body.max_degree` 上限约束）。
 * 返回注册到世界中的源索引（≥0 成功；-1 参数错 / world 为 null）。
 */
int32_t cosmos_world_add_celestial(struct CosmosWorld *world,
                                   int32_t celestial_id,
                                   uint32_t max_sh_degree);

/**
 * 注册一个自然卫星（月球）引力源，按 `mps_formula::celestial_data::MOONS`
 * 数组下标查找。越界或空世界返回 -1，成功返回内部索引（与 `add_celestial` 同语义）。
 */
int32_t cosmos_world_add_moon(struct CosmosWorld *world,
                              int32_t moon_index);

/**
 * 把已插入的刚体登记为 n-body 互引力质点源（给定质量 kg）。
 * `body` 是 `cosmos_world_insert_body` 返回的 packed handle。返回 1 / 0。
 *
 * `mass` 必须有限且为正——非法时返回 0（`ERR_INVALID_ARGUMENT`），不登记源
 * （与 `world::add_n_body` 的拒绝语义一致）。
 */
uint8_t cosmos_world_add_n_body(struct CosmosWorld *world, uint64_t body, double mass);

/**
 * 插入 builder，返回打包的 body 句柄（0 = 失败）。builder 所有权转移。
 * 连带把质量登记为 n-body 源。`mass` 非法（非有限/非正）时不登记源，但
 * builder 仍会被插入（返回其句柄）。
 */
uint64_t cosmos_world_insert_body_as_gravity_source(struct CosmosWorld *world,
                                                    struct CosmosRigidBodyBuilder *builder,
                                                    double mass);

/**
 * 插入 builder，返回打包的 body 句柄（0 = 失败）。builder 所有权转移。
 */
uint64_t cosmos_world_insert_body(struct CosmosWorld *world,
                                  struct CosmosRigidBodyBuilder *builder);

/**
 * 设置某刚体的环境扰动配置（大气阻力 + 太阳光压 + 太阳风动压 +
 * Chandrasekhar 动力学摩擦）。返回 1 / 0。
 *
 * 全部数值参数须为有限值（0 = 未配置的合法值）：`N/`±Inf` 会经
 * atmospheric_drag / solar_pressure / solar_wind / dynamical_friction 直接把
 * 非有限值注进合力、污染积分态。非法 → 返回 0（`ERR_INVALID_ARGUMENT`），
 * 不触碰扰动表。`enable_*` 是 int 开关，不参与校验。
 *
 * `sun_position` 通过 `cosmos_world_set_sun_position` 单独设置；太阳风方向
 * 复用 `sun_position → 刚体位置` 的世界方向。
 */
uint8_t cosmos_world_set_perturbation(struct CosmosWorld *world,
                                      uint64_t body,
                                      double drag_coefficient,
                                      double area,
                                      int32_t enable_drag,
                                      double reflectivity,
                                      double optical_area,
                                      int32_t enable_solar,
                                      double solar_wind_proton_density,
                                      double solar_wind_speed,
                                      double solar_wind_area,
                                      int32_t enable_solar_wind,
                                      double friction_background_density,
                                      double friction_coulomb_log,
                                      int32_t enable_dynamical_friction);

/**
 * 推进一步，返回一个 `int` 编码的 `StepResult`：
 * - `>0`：`Stepped(n)` —— 实际推进的秒数 ×1000；
 * - `-1`：`Substepped`（拆子步完成）；
 * - `-2`：`Skipped(NonFinite)`（dt 为 NaN/Inf）；
 * - `-3`：`Skipped(NonPositive)`（dt ≤ 0）；
 * - `-4`：`Skipped(TooLarge)`（dt 超过 30s 硬上限）；
 * - [`i32::MIN`]：**panic 兜底哨兵**（[`STEP_PANIC_SENTINEL`]）——不可能与
 *   任何合法返回混淆；此时已 `set_error(ERR_INTERNAL, "internal panic")`，
 *   宿主可用 `abiLastErrorCode` 区分。
 */
int32_t cosmos_world_step(struct CosmosWorld *world, double dt);

/**
 * 循环 ` 次推进 `dt`，任一步非法整批拒。
 * 返回 0 = 成功；1 = NonFinite；2 = NonPositive；3 = TooLarge。
 */
int32_t cosmos_world_step_n(struct CosmosWorld *world, double dt, uint32_t n);

/**
 * 创建共享内存 arena（Java 零拷贝命令通道 + 状态回读）。
 *
 * 写入 `out_address` / `out_size`（传 `n 可跳过对应输出）；返回的 `*mut CosmosWorld`
 * 不变。一个世界最多一个 arena，已存在则原样保留并返回 `false`。容量必须 >0 且
 * 不超过上限，总分配 ≤ 256 MiB。Java 侧用 `out_address`/`out_size` 把这块内存
 * 映射成 native-order 的 `ByteBuffer`，命令环写入 + body 槽零拷贝读取都走它。
 *
 * # Safety
 * `world` 须为 `cosmos_world_create` 产出的有效指针或 null；`out_address` /
 * `out_size` 若为非负则指向 8 字节可写内存。
 */
int32_t cosmos_world_create_shared_arena(struct CosmosWorld *world,
                                         uint32_t max_bodies,
                                         uint32_t max_commands,
                                         uint64_t *out_address,
                                         uint64_t *out_size);

/**
 * 销毁共享 arena（若有的话）。`n world 是 no-op。销毁前 Java 必须已释放映射
 * 该 arena 的 `ByteBuffer`，否则会 use-after-free。
 *
 * # Safety
 * `world` 须为 `cosmos_world_create` 产出的有效指针或 null。
 */
void cosmos_world_destroy_shared_arena(struct CosmosWorld *world);

/**
 * 取 arena 基地址（无 arena 时返回 0）。供 Java 映射 `ByteBuffer` 的地址来源。
 *
 * # Safety
 * `world` 须为 `cosmos_world_create` 产出的有效指针或 null。
 */
uint64_t cosmos_world_get_shared_arena_address(const struct CosmosWorld *world);

/**
 * 取 arena 总字节大小（无 arena 时返回 0）。供 Java 映射 `ByteBuffer` 的容量来源。
 *
 * # Safety
 * `world` 须为 `cosmos_world_create` 产出的有效指针或 null。
 */
uint64_t cosmos_world_get_shared_arena_size(const struct CosmosWorld *world);

/**
 * 取刚体当前位置（3×f64）。`out` 指向 24 字节 native 缓冲（`Vec3`）。
 * 返回 1 成功 / -1 句柄无效或 world 为 null。
 */
int32_t cosmos_body_translation_out(const struct CosmosWorld *world,
                                    uint64_t body,
                                    struct Vec3 *out);

/**
 * 取刚体当前线速度（3×f64）。返回 1 成功 / -1 失败。
 */
int32_t cosmos_body_linvel_out(const struct CosmosWorld *world, uint64_t body, struct Vec3 *out);

/**
 * 取刚体质量（kg）。`-1.0` 表示句柄无效 / world 为 null。
 */
double cosmos_body_mass(const struct CosmosWorld *world, uint64_t body);

/**
 * Hill 球半径（m）：刚体作为卫星时其自引力主导范围，与 Roche 极限互补。
 *
 * 主星质量由 `cosmos_world_set_central_body` 注册的天体 GM/G 反算；卫星质量
 * 取自刚体本身；`semi_major_axis`（m）与 `eccentricity`（0..=1）由调用方提
 * 供。`N 表示无 `central_body` / 句柄无效 / 参数非法。
 */
double cosmos_hill_radius_for(const struct CosmosWorld *world,
                              uint64_t body,
                              double semi_major_axis,
                              double eccentricity);

/**
 * 当前动态刚体数量。
 */
uint32_t cosmos_world_dynamic_body_count(const struct CosmosWorld *world);

/**
 * 动态刚体数量（用于 sizing `cosmos_world_dynamic_body_snapshot` 调用）。
 *
 * 与 [`cosmos_world_dynamic_body_count`] 在当前实现里返回相同数；
 * 单独导出独立计法以与 mps-core `world_dynamic_body_snapshot_count`
 * 的 ABI 形态对齐——Java 端可以以完全相同的 Java 代码模式先用
 * `cosmosWorldDynamicBodySnapshotCount` 拿到 N，分配 `long[N]` 与
 * `double[N * 7]`，再调 `cosmosWorldDynamicBodySnapshot` 拉一次全数据。
 *
 * # Safety
 * `world` 可为 null（返回 0），其余情形须是 `cosmos_world_create` 产出的有效指针。
 */
uint32_t cosmos_world_dynamic_body_snapshot_count(const struct CosmosWorld *world);

/**
 * 批量快照动态刚体的 handle + pose（7 f64/body：pos3 + quat4）。
 *
 * 与 mps-core `world_dynamic_body_snapshot` 完全平行，目的同样：把每 tick
 * Java 端原本要按 N 次 `cosmos_body_translation_out` 往返取所有 pos 的
 * 路径合并成**一次 JNI 调用 + 一份连续 f64[]**——N=1000 卫星的取位延迟
 * 从 ~600 µs/tick 砍到 ~50 µs/tick（见 `性能分析.MD` §11.1 / §12.1，
 * M1 + L1 同根改动）。
 *
 * # 布局
 * - `out_handles[i]`: `pack_handle = (idx << 32) | generation` —— 与
 *   `cosmos_insert_body` / `cosmos_body_translation_out` 等所有 cosmos
 *   body handle ABI 一致（**注意**：与 mps-core 的 `+1/-1` 编码不同）。
 * - `out_values[i * 7 .. i * 7 + 3]`：位置 `pos.x, pos.y, pos.z`
 * - `out_values[i * 7 + 3 .. i * 7 + 7]`：旋转 `quat.i, quat.j, quat.k, quat.w`
 *   （与 rapier3d `Rotation::xyzw` 顺序一致，Java 端可以直接映射到
 *   `Quatd(i, j, k, w)` 或 JOML `Quaterniond`）。
 *
 * 只写动态刚体（`is_dynamic() == true`），跳过 fixed / kinematic —— 与
 * `dynamic_body_count` / `cosmosWorldDynamicBodySnapshotCount` 一致。容量
 * 不够时只填到 `capacity` 为止并返回实际数量；调用方应按 count 先分配。
 *
 * # 返回值
 * 实际写入的 body 数；任一前置参数非法返回 0（并 `set_error`）：
 * - `world` null → `ERR_NULL_POINTER`，返回 0
 * - `out_handles` / `out_values` null，或 `capacity == 0`，
 *   或 `capacity > MAX_OUTPUT_CAPACITY` → `ERR_CAPACITY`，返回 0
 *
 * # Safety
 * `out_handles` 指向至少 `capacity` 个 `u64` 可写内存；`out_values` 指向
 * 至少 `capacity * 7` 个 `f64` 可写内存。`world` 须为 `cosmos_world_create`
 * 产出的指针或 null。调用方应在写入完成前不让另一线程同时操作这两个缓冲。
 */
uint32_t cosmos_world_dynamic_body_snapshot(const struct CosmosWorld *world,
                                            uint64_t *out_handles,
                                            double *out_values,
                                            uint32_t capacity);

/**
 * 启用无线电子世界。之后天体可注册为反射体、收发器可注册/发射。
 */
uint8_t cosmos_world_enable_radio(struct CosmosWorld *world);

/**
 * 查询无线电子世界是否已启用。
 */
uint8_t cosmos_world_radio_enabled(const struct CosmosWorld *world);

/**
 * 设置无线电波速（m/s）。Java 建完 cosmos 世界后调一次；非法值回落默认值。
 * 返回 1 成功 / 0 world 无效或未启用 radio。
 */
uint8_t cosmos_world_radio_set_wave_speed(struct CosmosWorld *world,
                                          double speed);

/**
 * 读回当前无线电波速（m/s）；world 无效或未启用 radio 返回 0。
 */
double cosmos_world_radio_wave_speed(const struct CosmosWorld *world);

/**
 * 注册一个反射天体：`body` 是打包的刚体句柄（`pack_handle`），`radius` 米。
 */
uint8_t cosmos_world_radio_add_reflector(struct CosmosWorld *world, uint64_t body, double radius);

/**
 * 移除反射天体。
 */
void cosmos_world_radio_remove_reflector(struct CosmosWorld *world, uint64_t body);

/**
 * 注册/覆盖一个收发器节点。
 *
 * 参数布局（全部 f64，按顺序）：
 * `id, px, py, pz, vx, vy, vz, dx, dy, dz, frequency, power, sensitivity,
 *  rx_gain, tx_gain, beam_angle, owner_body, rx_beam_angle`。
 * `owner_body`：节点所属刚体句柄（飞船），0 表示无（用于跳过源自身反射）。
 */
uint8_t cosmos_world_radio_register_node(struct CosmosWorld *world,
                                         const double *values);

/**
 * 注销收发器节点（`id` 按 u64 位型传入 f64 槽，即 `f64::from_bits(id)`）。
 */
void cosmos_world_radio_unregister_node(struct CosmosWorld *world, double id);

/**
 * 提交一个活跃信号（发射）。
 *
 * 参数布局（f64，按顺序）：
 * `id, birth_ms, ox, oy, oz, ovx, ovy, ovz, odx, ody, odz,
 *  frequency, energy, tx_gain, beam_angle, owner_body`
 */
uint8_t cosmos_world_radio_submit_signal(struct CosmosWorld *world, const double *values);

/**
 * 取走本轮传播结果：`out` 指向 `capacity * 4` 个 f64 缓冲，
 * 每条 = `signal_id, rx_node_id, received_power, received_frequency`（f64 位型存 id）。
 * 返回实际条数。
 *
 * - `capacity == 0` → 返回 0（`ERR_INVALID_ARGUMENT`），先于 out 指针校验；
 * - `out` 为 null 且 `capacity > 0` → 返回 0（`ERR_NULL_POINTER`）。
 */
uint32_t cosmos_world_radio_take_results(struct CosmosWorld *world, double *out, uint32_t capacity);

/**
 * 显式推进一轮无线电传播（节点/信号提交后调用；读取最新天体位置）。
 * 返回 1 成功 / 0 world 无效或未启用 radio。
 */
uint8_t cosmos_world_radio_step(struct CosmosWorld *world);

/**
 * 自动 recenter：仅当 `pivot` 刚体距世界原点超过 `threshold` 米时，以
 * pivot 位置为参考执行浮动原点重定位（见 `CosmosWorld::recenter`）。
 *
 * 返回 1 = 已执行 recenter，`out_offset`（3×f64，24 字节）收到实际平移量；
 * 返回 0 = 未触发（距离未超阈值 / pivot 无效 / threshold 非法）或 world
 * 为 null——未触发不是错误，不写错误槽。`threshold <= 0` 视为非法配置，
 * 写 `ERR_INVALID_ARGUMENT`。
 *
 * # Safety
 * `world` 必须是 `cosmos_world_create` 返回的指针（或 null）；`out_offset`
 * 为 null 时允许（调用方只要布尔结果），非 null 必须指向 3 个可写 f64。
 */
uint8_t cosmos_world_auto_recenter(struct CosmosWorld *world,
                                   uint64_t pivot,
                                   double threshold,
                                   double *out_offset);

/**
 * 新建一个根帧，返回帧 id（`>= 1`；`0` = 失败）。
 *
 * 帧 id 是**本世界内**的单调句柄，不复用、不可跨世界使用（跨世界传入会得到
 * [`COSMOS_FRAME_UNKNOWN_FRAME`]）。见
 * [ADR-0049](../../../docs/adr/0049-reference-frame-graph.md)。
 */
uint32_t cosmos_frame_add_root(struct CosmosWorld *world);

/**
 * 在 `parent` 下建子帧，原点相对父帧偏移 `(dx, dy, dz)` 米；返回子帧 id。
 *
 * 静态帧（姿态恒等、不转）。要行星固连系这类**转动帧**用
 * [`cosmos_frame_add_child_spinning`]。
 */
uint32_t cosmos_frame_add_child(struct CosmosWorld *world,
                                uint32_t parent,
                                double dx,
                                double dy,
                                double dz);

/**
 * 在 `parent` 下建一个**带标准层级**的子帧（[ADR-0054]，静态帧）。
 *
 * `level` 是 `COSMOS_LEVEL_*`（0..=7）。父帧已声明层级且子层级没有严格更深时
 * 返回 `COSMOS_FRAME_LEVEL_OUT_OF_ORDER`——这条校验存在是因为「卫星挂在宇宙
 * 根下」数值上能算，但会绕开应有的公共祖先，让跨尺度换算回到「两个 `1e26`
 * 相减」。
 *
 * 返回帧 id（`>= 1`；`0` = 失败）。
 *
 * [ADR-0054]: ../../../docs/adr/0054-cosmos-frame-hierarchy.md
 */
uint32_t cosmos_frame_add_child_leveled(struct CosmosWorld *world,
                                        uint32_t parent,
                                        double dx,
                                        double dy,
                                        double dz,
                                        uint32_t level);

/**
 * 把某帧的原点设成若干质量点的**质量加权质心**（多恒星标定点，[ADR-0054]）。
 *
 * `members` 是扁平的 `[x, y, z, mass, x, y, z, mass, ...]`（4 个 f64 一组），
 * 坐标在 `frame` 的**父帧**里表达。原点取 `Σmᵢrᵢ / Σmᵢ`，于是「谁绕谁」不必
 * 回答：各恒星都相对同一个点标定。
 *
 * 用父帧坐标而不是根帧坐标是必须的：`1e26` 处算质心会把 `1e16` 的间距整个抹掉。
 *
 * 返回 `0` = 成功，其余为 `COSMOS_FRAME_*` 码。
 */
uint32_t cosmos_frame_set_barycenter(struct CosmosWorld *world,
                                     uint32_t frame,
                                     const double *members,
                                     uint32_t member_count);

/**
 * 把一个带帧体**跨帧重挂**（彗星捕获 / 逃逸，[ADR-0054]）。
 *
 * 坐标经**最近公共祖先**换算、速度换基，然后重建根帧缓存视图。逃逸是反向调用
 * （行星帧 → 恒星帧），同一个入口。
 *
 * 返回 `0` = 成功，其余为 `COSMOS_FRAME_*` 码（`DIFFERENT_ROOT` 表示两帧不在
 * 同一棵树；失败时**不改任何状态**）。
 *
 * [ADR-0054]: ../../../docs/adr/0054-cosmos-frame-hierarchy.md
 */
uint32_t cosmos_body_reparent_frame(struct CosmosWorld *world,
                                    uint64_t body,
                                    uint32_t new_frame);

/**
 * 在 `galaxy` 下建一个**星域**帧，原点由 i64 均匀格点算出（[ADR-0055]）。
 *
 * 星域是**均匀 i64 格点**：索引精确、原点精确、相邻星域间距恒等于 `2^edge_exp`。
 * 原点**不能**由调用方随便给——允许自由偏移就等于丢掉那三条精确性，所以这里只
 * 收索引与边长指数。
 *
 * 返回帧 id（`>= 1`；`0` = 失败）。
 *
 * `index_bytes` 指向 **48 字节**：三个分量各 16 字节**大端二进制补码**
 * （[`crate::sector::SECTOR_INDEX_BYTES`]）。这个形状是给 Java 的
 * ew BigInteger(byte[])` 用的——两端不需要任何字节序/符号位约定。
 *
 * [ADR-0055]: ../../../docs/adr/0055-sector-lattice.md
 */
uint32_t cosmos_frame_add_sector(struct CosmosWorld *world,
                                 uint32_t galaxy,
                                 uint32_t edge_exp,
                                 const uint8_t *index_bytes);

/**
 * 读某帧的星域索引（写 48 字节大端补码）与边长指数。返回 `1` = 是星域帧，`0` = 不是。
 */
uint32_t cosmos_frame_sector_out(const struct CosmosWorld *world,
                                 uint32_t frame,
                                 uint8_t *out_index_bytes,
                                 uint32_t *out_edge_exp);

/**
 * 把一个**星系坐标**点查成星域索引（写 48 字节大端补码）。
 *
 * 返回 `1` = 查到，`0` = 图里还没有星域划分、坐标非有限、或索引超出 `2^52`。
 */
uint32_t cosmos_world_sector_of(const struct CosmosWorld *world,
                                double x,
                                double y,
                                double z,
                                uint8_t *out_index_bytes);

/**
 * 星域索引的**精确半径**（`2^52`），写 16 字节大端补码。
 *
 * `MAX_SECTOR_INDEX` 的 ABI 形态。**必须走函数**：`#define` 会让 C 侧拿到
 * `1 << 52`——在 C 里那是 `int` 左移 52 位（未定义行为）。而且它是 `i128`，
 * 只能按 16 字节传。
 *
 * 见 [ADR-0055](../../../docs/adr/0055-sector-lattice.md)。
 */
uint32_t cosmos_sector_max_index_out(uint8_t *out_index_bytes);

/**
 * 每个索引分量在 FFI / JNI / arena 里占的字节数（16）。
 */
uint32_t cosmos_sector_component_bytes(void);

/**
 * 一个完整星域索引的字节数（48 = 3 × 16）。
 */
uint32_t cosmos_sector_index_bytes(void);

/**
 * 默认星域边长指数（`edge = 2^53 m ≈ 0.95 ly`）。
 */
uint32_t cosmos_sector_default_edge_exp(void);

/**
 * 在 `universe` 下建一个**宇宙域**帧，原点由格点算出（[ADR-0056]）。
 *
 * `index_bytes` 指向 **96 字节**（[`crate::domain::DOMAIN_INDEX_BYTES`]）。
 * 返回帧 id（`>= 1`；`0` = 失败）。
 *
 * [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md
 */
uint32_t cosmos_frame_add_domain(struct CosmosWorld *world,
                                 uint32_t universe,
                                 uint32_t edge_exp,
                                 const uint8_t *index_bytes);

/**
 * 读某帧的宇宙域索引（写 96 字节）与边长指数。返回 `1` = 是域帧，`0` = 不是。
 */
uint32_t cosmos_frame_domain_out(const struct CosmosWorld *world,
                                 uint32_t frame,
                                 uint8_t *out_index_bytes,
                                 uint32_t *out_edge_exp);

/**
 * 把一个**世界坐标**点查成宇宙域索引（写 96 字节）。
 *
 * 返回 `1` = 查到，`0` = 图里还没有域划分、坐标非有限、或查出的索引超 256 位。
 */
uint32_t cosmos_world_domain_of(const struct CosmosWorld *world,
                                double x,
                                double y,
                                double z,
                                uint8_t *out_index_bytes);

/**
 * 每个域索引分量的字节数（32）与完整索引的字节数（96）。
 */
uint32_t cosmos_domain_component_bytes(void);

/**
 * 一个完整域索引的字节数（96 = 3 × 32）。
 */
uint32_t cosmos_domain_index_bytes(void);

/**
 * 默认宇宙域边长指数（`2^80 m ≈ 1.21e24 m`）。
 */
uint32_t cosmos_domain_default_edge_exp(void);

/**
 * 把某个域帧纳入加载/卸载管理。返回 `0` = 成功。
 *
 * 建完域帧（`cosmos_frame_add_domain`）后调一次。不登记也能用，只是无法卸载。
 */
uint32_t cosmos_domain_register(struct CosmosWorld *world,
                                uint32_t frame);

/**
 * **卸载**一个域：快照权威状态进缓存，并冻结域内动态体。
 *
 * 卸载后该域内的体在 arena 里表现为**空槽**（`gen = 0`），宿主因此不再为它占
 * 镜像内存。已是卸载态返回 `0`（幂等）。
 */
uint32_t cosmos_domain_unload(struct CosmosWorld *world,
                              uint32_t frame);

/**
 * **加载**一个域：从缓存恢复帧状态与体内权威状态，并还原体型。
 *
 * 已是加载态返回 `0`（幂等）。
 */
uint32_t cosmos_domain_load(struct CosmosWorld *world, uint32_t frame);

/**
 * 该域是否已加载。返回 `1` = 已加载，`0` = 已卸载，`-1` = 该帧不是已登记的域。
 */
int32_t cosmos_domain_is_loaded(const struct CosmosWorld *world,
                                uint32_t frame);

/**
 * 已加载的域数。
 */
uint32_t cosmos_domain_loaded_count(const struct CosmosWorld *world);

/**
 * 宇宙**时间戳**（秒）：整个世界共同的仿真时间轴（[ADR-0057]）。
 *
 * 域归档时记下它，重载时据此算缺口。
 *
 * [ADR-0057]: ../../../docs/adr/0057-universe-timestamp.md
 */
int64_t cosmos_world_time(const struct CosmosWorld *world);

/**
 * 把时间轴设到某个时刻（离线续跑对齐历元）。返回 `0` = 成功。
 *
 * 只改时间标签，不动任何体/帧状态；要「让世界演化到某时刻」用
 * [`cosmos_domain_restore_catch_up`]。
 */
uint32_t cosmos_world_set_time(struct CosmosWorld *world, int64_t micros);

/**
 * **读档 + 补算到世界现在**（[ADR-0057]）。
 *
 * 域被卸载了 Δt，重载时把 Δt 补上：只让该域的体参与积分，其余体临时冻结，然后
 * 按世界 `dt` 分步推进。补算**不推进世界时钟**（消耗的是积压）。
 *
 * `out_steps`（可为 null）写入实际补了多少步；`out_gap`（可为 null）写入缺口秒数。
 *
 * 返回 `0` = 成功；`1013` = 路径不是绝对；`1012` = 文件缺失/损坏/其它 IO。
 *
 * [ADR-0057]: ../../../docs/adr/0057-universe-timestamp.md
 */
uint32_t cosmos_domain_restore_catch_up(struct CosmosWorld *world,
                                        uint32_t frame,
                                        const uint8_t *path,
                                        uint32_t path_len,
                                        uint32_t *out_steps,
                                        int64_t *out_gap);

/**
 * 已卸载的域数。
 */
uint32_t cosmos_domain_unloaded_count(const struct CosmosWorld *world);

/**
 * **卸载并归档**一个宇宙域到**绝对文件路径** `path`（[ADR-0056] §7）。
 *
 * 路径必须是**绝对**的（`C:\saves\dom1.mpsdom`、`/saves/dom1.mpsdom`）：相对路径
 * 会随宿主的工作目录漂移，同一个域两次卸载可能落到不同文件。传相对路径返回
 * `COSMOS_FRAME_ARCHIVE_PATH`(1013) 且**不改动任何状态**。
 *
 * 目标目录不存在会自动创建；写入是原子的（`.tmp` + `rename`）。
 *
 * 返回 `0` = 成功；`1013` = 路径不是绝对/不是合法 UTF-8；`1012` = 其它 IO 失败；
 * 其余为 `COSMOS_FRAME_*` 帧图码。
 *
 * [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md
 */
uint32_t cosmos_domain_archive(struct CosmosWorld *world,
                               uint32_t frame,
                               const uint8_t *path,
                               uint32_t path_len);

/**
 * **从绝对文件路径**读回归档并恢复一个宇宙域（[ADR-0056] §7）。
 *
 * 三道校验见 [`CosmosWorld::domain_restore`]：帧号必须匹配、归档引用的帧必须仍在
 * 帧图里、校验和必须对。任何一条不过都**不**改动世界状态。
 *
 * 返回 `0` = 成功；`1013` = 路径不是绝对；`1012` = 文件缺失/损坏/其它 IO。
 *
 * [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md
 */
uint32_t cosmos_domain_restore(struct CosmosWorld *world,
                               uint32_t frame,
                               const uint8_t *path,
                               uint32_t path_len);

/**
 * **把整个世界存成快照**写到绝对路径（[ADR-0058]）。
 *
 * 与会话级的 `cosmos_domain_archive` 不同：这条连**体的定义**（质量、主惯量、体型、
 * 阻尼、`gravity_scale`）与**引力源**（n-body 质点、天体 J 带谐）一起存，所以
 * 「存盘 → 进程退出 → 新进程读回 → 继续跑」成立。
 *
 * 路径必须是**绝对**的（同 `cosmos_domain_archive`：相对路径随工作目录漂移）。
 * 目录不存在会自动创建；写入是原子的。
 *
 * 返回 `0` = 成功；`1013` = 路径不是绝对；`1012` = 写失败。
 *
 * [ADR-0058]: ../../../docs/adr/0058-world-snapshot.md
 */
uint32_t cosmos_world_save(const struct CosmosWorld *world,
                           const uint8_t *path,
                           uint32_t path_len);

/**
 * **冷启动**：从绝对路径读回世界快照并重建**整个**世界（[ADR-0058]）。
 *
 * 语义是「变成那个世界」而不是「合并」：现有帧图/体/引力源会被清空。合并会在句柄
 * 冲突时产生一个谁都解释不清的混合体。
 *
 * 返回 `0` = 成功；`1013` = 路径不是绝对；`1012` = 文件缺失/损坏；
 * `1014` = 档案与本程序的世界模型不同源（积分器序号/天体 id/体型不认识，或帧号与
 * 句柄对不上）。
 *
 * [ADR-0058]: ../../../docs/adr/0058-world-snapshot.md
 */
uint32_t cosmos_world_load(struct CosmosWorld *world,
                           const uint8_t *path,
                           uint32_t path_len);

/**
 * 读某帧声明的层级序号（`0..=7`）；未声明返回 `-1`、帧不存在返回 `-2`。
 */
int32_t cosmos_frame_level(const struct CosmosWorld *world, uint32_t frame);

/**
 * 设置某帧的**可读名字**（UTF-8，如 `"银河系"` / `"猎户臂 0 号星域"`）。
 *
 * `n 为 null 或 ame_len == 0` = **清除**名字（「空名字」与「无名字」是同一件
 * 事，见 `FrameGraph::set_name`）。写入后它会随域存档一起落盘并在恢复时带回来
 * （[ADR-0056] §7）。
 *
 * 名字**不参与任何计算**：改名前后 `step` 出的状态逐位相同。
 *
 * 返回 `0` = 成功；`ERR_NULL_POINTER` = world 为 null；`ERR_INVALID_ARGUMENT` =
 * 不是合法 UTF-8；`ERR_CAPACITY` = 超长；`COSMOS_FRAME_UNKNOWN_FRAME` = 帧不存在。
 *
 * [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md
 */
uint32_t cosmos_frame_set_name(struct CosmosWorld *world,
                               uint32_t frame,
                               const uint8_t *name,
                               uint32_t name_len);

/**
 * 读某帧名字的 **UTF-8 字节长度**（不含 NUL）。
 *
 * 返回 `>= 0` = 字节数（`0` = 没有名字）；`-1` = 帧不存在。
 *
 * 两段式读取的第一段：先问长度，再分配缓冲调 [`cosmos_frame_name_out`]。这样
 * ABI 既不用「猜一个够大的缓冲」，也不会把半个 UTF-8 码点写进调用方的内存。
 *
 * **JNI 侧没有单独暴露这一条**：`cosmosFrameName` 内部就是这两段的合成，直接返回
 * `jstring`。这不是遗漏——两段式解决的是 C 调用方的**内存管理**问题（谁分配、
 * 多大），而 Java 的 `String` 由 JVM 管，暴露出来只会让宿主多做一次无意义的往返。
 * 所以这两个入口「无 JNI」是设计决定，不是覆盖缺口。
 */
int64_t cosmos_frame_name_len(const struct CosmosWorld *world,
                              uint32_t frame);

/**
 * 把某帧名字的 UTF-8 字节写进 `out_name`（**不写 NUL**）。
 *
 * 返回名字的**完整字节数**，与是否真的写入无关：
 *
 * - `out_name` 非 null 且 `capacity >= 返回长度` → 已写入；
 * - 否则**一个字节都不写**，调用方按返回值扩容后重调（不会出现半截 UTF-8）。
 *
 * `0` = 没有名字；`-1` = world 为 null 或帧不存在。
 */
int64_t cosmos_frame_name_out(const struct CosmosWorld *world,
                              uint32_t frame,
                              uint8_t *out_name,
                              uint32_t capacity);

/**
 * 在 `parent` 下建一个**转动**帧（行星固连系），原点偏移 `(dx, dy, dz)` 米、
 *
 * 住进这种帧的体会拿到科氏力 `−2ω×v` 与离心力 `−ω×(ω×r)`（
 * [ADR-0051](../../../docs/adr/0051-rotating-frame-dynamics.md)）。帧姿态每 `step`
 * 按 `ω·dt` 前进，所以重演复现同样的 `dt` 序列就能逐位对齐。
 *
 * 祖先帧也在转时返回 `COSMOS_FRAME_NESTED_ROTATION`（拒绝而非近似）。
 */
uint32_t cosmos_frame_add_child_spinning(struct CosmosWorld *world,
                                         uint32_t parent,
                                         double dx,
                                         double dy,
                                         double dz,
                                         double wx,
                                         double wy,
                                         double wz);

/**
 * 设置某帧的角速度（`0` = 停转）。返回 `0` = 成功，否则为 `COSMOS_FRAME_*` 码。
 */
uint32_t cosmos_frame_set_angular_velocity(struct CosmosWorld *world,
                                           uint32_t frame,
                                           double wx,
                                           double wy,
                                           double wz);

/**
 * 设置某帧相对父帧的姿态（四元数 `(qi, qj, qk, qw)`）。
 *
 * 与角速度独立：姿态是**当前角度**，角速度是它的变化率。`step` 只按角速度前进
 * 姿态，本入口用于把帧初始化到某个历元角度。
 * 返回 `0` = 成功，否则为 `COSMOS_FRAME_*` 码。
 */
uint32_t cosmos_frame_set_rotation(struct CosmosWorld *world,
                                   uint32_t frame,
                                   double qi,
                                   double qj,
                                   double qk,
                                   double qw);

/**
 * 读某帧相对父帧的角速度（3×f64）。返回 `1` = 写出，`0` = 帧不存在。
 */
uint32_t cosmos_frame_angular_velocity_out(const struct CosmosWorld *world,
                                           uint32_t frame,
                                           double *out_xyz);

/**
 * 把刚体登记到 `frame` 下，**帧内坐标由调用方直接给**（`lx, ly, lz` 米）。
 *
 * 这是多尺度场景的正确入口：从根帧坐标反推会丢位（`1e26 + 7e6 == 1e26`）。
 * 返回 `0` = 成功，其余为 [`COSMOS_FRAME_OK`] 的码。
 */
uint32_t cosmos_body_assign_frame_local(struct CosmosWorld *world,
                                        uint64_t body,
                                        uint32_t frame,
                                        double lx,
                                        double ly,
                                        double lz);

/**
 * 取消刚体的帧作用域（回到根帧路径）。返回 `1` = 取消了，`0` = 本来就没有。
 */
uint32_t cosmos_body_detach_frame(struct CosmosWorld *world,
                                  uint64_t body);

/**
 * 取刚体的**帧内**位置（3×f64, 24 字节）；不带帧时写根帧位置并把返回置 0。
 *
 * 返回 `1` = 写的是帧内坐标，`0` = 写的是根帧坐标（体不带帧）。
 */
uint32_t cosmos_body_frame_local_out(const struct CosmosWorld *world,
                                     uint64_t body,
                                     double *out_xyz);

/**
 * 取刚体所属帧 id（1 起）；不带帧返回 0。
 */
uint32_t cosmos_body_frame_id(const struct CosmosWorld *world, uint64_t body);

/**
 * 当前带帧刚体数（`frames.is_active()` 的量化形式）。
 */
uint32_t cosmos_world_framed_body_count(const struct CosmosWorld *world);

/**
 * 帧数（含根帧；不含「已丢弃的槽」——本模块不提供删除）。
 */
uint32_t cosmos_world_frame_count(const struct CosmosWorld *world);

/**
 * 两体之间的位移，**在最近公共祖先的坐标里**算（跨尺度引力的正确入口）。
 *
 * 写 3×f64 到 `out_xyz`；返回 `0` = 成功，其余为 [`COSMOS_FRAME_OK`] 的码
 * （典型：两体分属不同根 → `DIFFERENT_ROOT`；任一不带帧 → `UNKNOWN_FRAME`）。
 */
uint32_t cosmos_separation_between_bodies(const struct CosmosWorld *world,
                                          uint64_t body_a,
                                          uint64_t body_b,
                                          double *out_xyz);

/**
 * 一个 scope 条目占几槽（12）。宿主算缓冲大小用。
 */
uint32_t cosmos_frame_scope_slots(void);

/**
 * 一个 attach 条目占几槽（8）。
 */
uint32_t cosmos_frame_attach_slots(void);

/**
 * 把当前帧作用域状态导出成 **v3 录制的两段槽**，写进调用方缓冲。
 *
 * 先传 `(null, 0, null, 0)` 查容量：返回值高 16 位是 scope **条目数**、
 * 低 16 位是 attach **条目数**（宇宙场景两者都是个位数到几十，16 位够）。再按
 * `条目数 × cosmos_frame_scope_slots()` / `× cosmos_frame_attach_slots()` 分配。
 *
 * 也可以只导出其中一段（另一段指针传 `n 表示「不要」）。
 *
 * 这两段就是 `debug_recording_push_frame_scope` /
 * `debug_recording_push_frame_attach` 的入参形状，调用方不需要自己换算。
 * 布局见 [ADR-0053](../../../docs/adr/0053-frame-replay-driver.md)。
 */
uint32_t cosmos_world_export_frame_slots(const struct CosmosWorld *world,
                                         double *out_scopes,
                                         uint32_t out_scope_items,
                                         double *out_attaches,
                                         uint32_t out_attach_items);

/**
 * 把当前帧作用域的**宇宙域段**导出（v5，[ADR-0056]）。
 *
 * 与 [`cosmos_world_export_frame_slots`] 分开一个入口而不是给它加参数：那个入口
 * 是**已发布**的 ABI（参数表与返回值编码都被宿主编译进二进制），加参数即破坏。
 *
 * - `out_domains == null` → 只查询，返回**域条目数**；
 * - 否则返回 `0` = 成功，`COSMOS_FRAME_UNKNOWN_FRAME` = 缓冲不足。
 *
 * 每项 `cosmos_frame_domain_slots()` 个 f64 槽，形状与
 * `debug_recording_push_frame_domain` 的入参一致。**不导出域段就等于录出来的帧
 * 丢掉域归属**，而动力学仍然逐位一致——这种缺失不会让任何数值测试变红。
 *
 * [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md
 */
uint32_t cosmos_world_export_frame_domains(const struct CosmosWorld *world,
                                           double *out_domains,
                                           uint32_t out_domain_items);

/**
 * 一个宇宙域条目占多少 f64 槽（`DOMAIN_SLOTS` 的 ABI 形态）。
 */
uint32_t cosmos_frame_domain_slots(void);

/**
 * 从 v3 录制的两段槽**恢复**帧作用域（读档继续跑）。
 *
 * `scopes` / `attaches` 的形状与 [`cosmos_world_export_frame_slots`] 的输出、
 * `debug_recording_push_frame_*` 的入参完全一致——录下来喂回去不需要任何换算。
 *
 * 语义是「把状态设成录制值」：已存在的帧被覆盖（含姿态与角速度），缺失的帧按
 * 拓扑补建，带帧体按 `packed_handle` 找回。所以调用方要先跑同样的场景构建拿到
 * 同样的句柄，再调本入口。
 *
 * 返回 `0` = 成功，其余为 `COSMOS_FRAME_*` 码。
 */
uint32_t cosmos_world_restore_frame_slots(struct CosmosWorld *world,
                                          const double *scopes,
                                          uint32_t scope_items,
                                          const double *attaches,
                                          uint32_t attach_items);

/**
 * **完整路径**：把一整段录制 blob 解码并应用到这个世界（含域段与跨帧重挂）。
 *
 * 为什么需要这条：cosmos_world_restore_frame_slots 只吃 scope/attach 两段（那是
 * 已发布的 ABI 形状），域段要走 cosmos_world_restore_frame_domains 补一次。
 * 而**唯一能一次拿全部信息的路径**是 `frame_replay::decode_recording——它解析
 * 帧头、magic、每帧的事件/scope/attach/domain 四段。它以前**没有任何 C ABI 出口**，
 * 于是外部宿主只能走捷径，"录下来直接喂回去"这条最自然的用法反而要自己拼三次调用。
 *
 * `blob` 是录制导出的 f64 槽（debug_recording_export 的输出）。`blob_items 是
 * **槽数**，不是字节数。
 *
 * 返回 `0` = 成功；COSMOS_FRAME_NON_FINITE = blob 损坏；
 * COSMOS_FRAME_UNKNOWN_FRAME = 拓扑接不上（父帧不存在等）。
 *
 * 语义是「按录制顺序逐帧应用」：同一帧号在后面的录制里出现时，后面的胜出——
 * 与 `restore_frame` 的「设成录制值」一致。
 *
 * [ADR-0053]: ../../../docs/adr/0053-frame-replay-bit-exact.md
 */
uint32_t cosmos_world_restore_recording(struct CosmosWorld *world,
                                        const double *blob,
                                        uint32_t blob_items);

/**
 * 一段录制 blob 里有多少帧（用于分配与校验；`0` = blob 太短/损坏）。
 *
 * 配合 [cosmos_world_restore_recording] 使用：宿主先问帧数，再决定是否值得
 * 走完整路径（帧数很多时它比裸槽路径慢，因为它逐帧解析四段）。
 */
uint32_t cosmos_recording_frame_count(const double *blob, uint32_t blob_items);

/**
 * 从**裸域段**恢复帧的宇宙域归属（v5，[ADR-0056] §7）。
 *
 * 为什么不给 `cosmos_world_restore_frame_slots` 加参数：那个入口是**已发布**的
 * ABI，加参数即破坏。域段走这条独立入口。
 *
 * **不调它不会报错**——只是回放出来的世界丢掉 `Frame::domain()`，动力学仍逐位一致。
 * 真实录制走 `decode_recording` 会带上域表；而「录下来直接喂回去」的宿主必须显式
 * 补这一次。
 *
 * `domain_items` 是**条目数**（不是槽数），每项 `cosmos_frame_domain_slots()` 槽。
 * 返回 `0` = 成功；`COSMOS_FRAME_NON_FINITE` = 槽损坏（非整数半肢等）。
 *
 * [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md
 */
uint32_t cosmos_world_restore_frame_domains(struct CosmosWorld *world,
                                            const double *domains,
                                            uint32_t domain_items);

/**
 * 用预置星表在银河系里建出其他恒星系（`Star` 帧 + 各自的 `Sector` 帧）。
 *
 * `galaxy`：银河系帧。传 `0` 表示**没有**，本入口自己建一条
 * `Universe → Domain → Galaxy` 骨架；传非零则复用（通常是太阳系那条，避免出现
 * 两个银河系）。
 *
 * 返回成功创建的 `Star` 帧数（失败返回 `ERR_*`）。`0` 也可能是「星表为空」——
 * 那是编译期常量，实际不会发生。
 *
 * # 为什么用计数而不是输出数组
 *
 * 帧号可以事后用 [`cosmos_frame_child_count`] / [`cosmos_frame_child_at`] 遍历，
 * 也可以按名字查（[`cosmos_frame_by_name`]）。给每个入口加输出指针会让 ABI 面
 * 膨胀，而真正需要的「建了多少」用一个计数就够。
 */
uint32_t cosmos_world_build_nearby_stars(struct CosmosWorld *world,
                                         uint64_t galaxy);

/**
 * 把星表里的恒星注册成引力源。`n` = 只注册最近的 `n` 颗，传 `0` 表示**全部**。
 *
 * 返回注册了几个。注意这需要先调用 [`cosmos_world_build_nearby_stars`]
 * ——没有帧的源会被跳过。
 *
 * `n` 的存在是因为**引力源数量直接决定每步成本**：29 颗恒星会让「只有一艘飞船」
 * 的场景每步算几十次引力，而多数场景只关心最近的那一颗。
 */
uint32_t cosmos_world_register_stellar_gravity(struct CosmosWorld *world,
                                               uint32_t n);

/**
 * 用预置系外行星数据建出 `Planet` 帧（挂在各自的母恒星帧下）。
 *
 * 返回成功创建的 `Planet` 帧数。母恒星帧不存在时该行星被跳过——所以应当先调用
 * [`cosmos_world_build_nearby_stars`]。
 */
uint32_t cosmos_world_build_exoplanets(struct CosmosWorld *world);

/**
 * 把系外行星注册成引力源（`mass_earth` 未知的跳过）。返回注册了几个。
 *
 * 需要先调用 [`cosmos_world_build_exoplanets`]。
 */
uint32_t cosmos_world_register_exoplanet_gravity(struct CosmosWorld *world);

/**
 * 某个天体引力源在**根帧**里的质心位置。返回 `1` = 成功、`0` = 失败。
 *
 * 需要它的理由：[`CelestialSource::position`] 的口径随 `frame` 变化——声明了帧
 * 就是**帧内**坐标。想拿「这根恒星在根帧里到底在哪」必须按帧图换算，也就是走这个
 * 入口。`index` 是 `0..cosmos_world_celestial_count()`。
 *
 * 位置写进 `out`（3 个 `f64`，`x y z`）。
 */
uint32_t cosmos_world_celestial_root_position(const struct CosmosWorld *world,
                                              uint32_t index,
                                              double *out);

/**
 * 按**名字**查帧，返回帧号（`>= 1`）；`0` = 没找到。
 *
 * 名字是宿主与数据层之间的天然键：预置星表用恒星名、系外行星用行星名、恒星系用
 * 星域索引描述。有了它，`build_*` 入口不必输出句柄数组，宿主也不必自己遍历帧树。
 *
 * 同名帧返回**第一个**；要全部用遍历。`name` 为 null 或 `name_len == 0` 时返回 `0`
 * （空名字不是一个键——空串与 null 在 `cosmos_frame_set_name` 里同义）。
 */
uint32_t cosmos_frame_by_name(const struct CosmosWorld *world,
                              const uint8_t *name,
                              uint32_t name_len);

/**
 * 天体引力源的数量（`0..count` 是最近一次 `cosmos_world_celestial_root_position`
 * 的合法 `index` 范围）。
 */
uint32_t cosmos_world_celestial_count(const struct CosmosWorld *world);

#ifdef __cplusplus
}  // extern "C"
#endif  // __cplusplus

#endif  /* COSMOS_H */
