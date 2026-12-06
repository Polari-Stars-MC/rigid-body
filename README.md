# mps — Motion Physics System

**mps** 既是米每秒，也是 Motion Physics System：一个 Rust workspace 物理引擎，用 **f64** 做刚体仿真，把世界、刚体、碰撞、查询、事件以及整个太空域收在一个稳定的 **C ABI** 后面。JVM 侧通过 JNI cdylib（`libmps`）或 FFM 直接调用它，Rapier 的类型从不跨越边界。

- 版本 **0.1.4**，edition 2024，**10 个 crate**，约 20 万行 Rust。
- 对外只有两种界面：生成的 C 头文件（`rigid_body.h`、`cosmos.h`）和 Java 类 `org.polaris2023.mps.MPSNative`。
- `rapier/` 是 vendored 的 Rapier fork，自己是独立 workspace，经 path 依赖进来。

英文版见 [README-en.md](README-en.md)。

## 为什么是 f64

长时轨道、航天任务和多体问题里 f32 的漂移不可接受；精度是默认，不是 feature。代价是内存占用和部分算子更贵，这条路是主动选的。

## 分层

| crate | 做什么 | 不做什么 |
| --- | --- | --- |
| `mps-formula` | 纯公式层：数值进、数值出（经典力学、连续介质、光学、量子、天体、航天……） | 不碰 Rapier、不碰 handle/arena、不持有物理世界 |
| `mps-core` | 通用刚体世界 + `mps_*` C ABI（软体、粒子、流体、破碎、铰接、查询、事件、共享内存仲裁） | 不把求解器类型送过 ABI |
| `mps-cosmos` | 独立太空世界 + `cosmos_*` C ABI（八级框架、天体引力、轨道、飞行、域/星区格点） | 不依赖 `mps-core` |
| `mps-jni` | JVM 装载的 cdylib（`[lib] name = "mps"`），导出 `Java_org_polaris2023_mps_*` | 不含物理逻辑 |
| `mps-ffm` | ABI 版本探针 + 公式层错误通道 | 不导出 JNI 符号 |
| `mps-test` | 全仓库测试镜像，一个 crate 一个 feature 目录 | 生产代码里不写测试 |
| `mps-web` | Dioxus SSR 文档站（zh-CN / en） | — |
| `mps-build-common` | 两个头文件共用的 cbindgen 调用 | — |
| `mps-bindgen-macro` | `#[java_struct]` / `#[java_enum]` 标记，供 `gen-java` 扫描 | 不生成任何运行时代码 |
| `xtask` | 验收门禁与生成器（`verify` / `dump-metrics` / `gen-java` / `web-audit`） | — |

依赖严格单向：`mps-formula` ← `mps-core` / `mps-cosmos` ← `mps-jni` / `mps-ffm` / `mps-test` / `mps-web`。`mps-cosmos` 不得依赖 `mps-core`。

## 规模（当前快照）

数字由 `cargo run -p xtask -- dump-metrics` 产出（源文件 `crates/mps-web/src/metrics.rs`，禁止手改），会随代码变化：

| 指标 | 数值 |
| --- | --- |
| 工作区 crate | 10 |
| 测试数（`mps-test`，镜像全部 crate） | 2086 |
| `mps-formula` 子模块（学科 + 科学家）/ 公开函数 | 147 / 938 |
| `mps-core` C 导出（`pub extern "C"`） | 1097 |
| `mps-cosmos` C 导出（`cosmos_*`） | 121 |
| `mps-formula` C 导出 | 163 |
| JNI 入口（`MPSNative` 方法） | 780 |
| 内置天体 / 卫星 | 10 / 30 |
| 可选重力模型 / 轨道积分器 | 4 / 6 |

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
- 顶级 ABI 版本在 `mps-ffm::ABI_VERSION`（当前 **4**），宿主加载后先比对再工作。
- 默认 features 为空；`anvilkit-bridge` / `relative-force` / `gpu` 门控的导出在头文件顶部有单独清单，并和测试侧白名单互相校验。
- 存档与快照都带版本号；读不出的存档会被明确拒绝，而不是给一个看似正常的空世界。

## 实战示例

下面都是照着当前头文件与 JNI 面写的，改 ABI 时这些片段要一起动（`xtask verify` 的 `headers-cc` 会先拦住不一致的头文件）。

### 1. 最小闭环：一个球落到地面（Java / JNI）

JNI 符号是 `Java_org_polaris2023_mps_MPSNative_<方法名>`，所以声明 native 方法的类必须正好叫 `org.polaris2023.mps.MPSNative`，包名写错只会在运行期变成 `UnsatisfiedLinkError`。

```java
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

public final class MPSNative {
    private static final int DYNAMIC = 0;          // BodyStatus_Dynamic

    public static native long worldCreate(double gx, double gy, double gz);
    public static native void worldDestroy(long world);
    public static native void worldStep(long world, double dt);
    public static native long rigidBodyBuilderCreate(int status);
    public static native void rigidBodyBuilderSetTranslation(long builder, double x, double y, double z);
    public static native long rigidBodyBuilderBuild(long builder);
    public static native long worldInsertRigidBody(long world, long memory_handle);
    public static native long colliderBuilderCreateSphere(double x, double y, double z, double radius);
    public static native long colliderBuilderBuild(long builder);
    public static native long worldInsertColliderWithParent(long world, long memory_handle, long parent);
    public static native void rigidBodyGetTranslationOut(long world, long body, long out_translation);
    public static native int abiLastErrorCode();

    public static void main(String[] args) {
        System.load(args[0]);                      // libmps.so / mps.dll / libmps.dylib

        long world = worldCreate(0, -9.81, 0);      // 重力朝 -y
        long builder = rigidBodyBuilderCreate(DYNAMIC);
        rigidBodyBuilderSetTranslation(builder, 0, 10, 0);
        long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));   // builder 所有权转移
        worldInsertColliderWithParent(
                world, colliderBuilderBuild(colliderBuilderCreateSphere(0, 0, 0, 0.5)), body);

        try (Arena arena = Arena.ofConfined()) {
            MemorySegment p = arena.allocate(24);   // Vec3 = 3 × f64
            for (int i = 0; i < 240; i++) {
                worldStep(world, 1.0 / 60.0);
                if (abiLastErrorCode() != 0) {      // 步进被拒：dt ≤ 0、NaN、或超过 1 s
                    throw new IllegalStateException("step rejected: " + abiLastErrorCode());
                }
            }
            rigidBodyGetTranslationOut(world, body, p.address());
            System.out.printf("y = %.3f m%n", p.get(ValueLayout.JAVA_DOUBLE, 8));
        } finally {
            worldDestroy(world);
        }
    }
}
```

```powershell
cargo build --release -p mps-jni                          # 产物：[lib] name = "mps"
javac -d out MPSNative.java
java -cp out org.polaris2023.mps.MPSNative "$PWD/target/release/libmps.so"
```

`world_step` 返回 `void`：被拒的步进不会给你返回值，只能从错误槽看（`abiLastErrorCode()`）。错误槽是线程本地的，而且**每个 cdylib 一份**——同时装了 `mps-jni` 和 `mps-ffm`，就要向产生错误的那一个去读。

### 2. 热循环：共享内存竞技场（每帧只调一次 JNI）

力的写入和状态读取都直接读写一块内存，`world_step` 是唯一一次 JNI 调用。命令行协议是 **v3**：命令槽 64 字节（`cmd_type@0`、`body_index@4`、`a0..a6@8..64`），并且 flags 的 16..32 位必须声明协议版本（`MPS_CMD_PROTOCOL_VERSION = 3`），否则**整批**命令被拒并记进拒绝计数。

```java
public static native boolean worldCreateSharedArena(long world, int maxBodies, int maxColliders,
        int maxEvents, int maxCommands, long outAddress, long outSize);

MemorySegment outAddr = arena.allocate(8), outSize = arena.allocate(8);
if (!worldCreateSharedArena(world, 1024, 1024, 256, 64, outAddr.address(), outSize.address()))
    throw new IllegalStateException("arena: " + abiLastErrorCode());

long addr = outAddr.get(ValueLayout.JAVA_LONG, 0);     // 两个 out 参数是 u64 地址 / 长度
long size = outSize.get(ValueLayout.JAVA_LONG, 0);

// 从 header 读区域偏移（不要自己按容量推算）：
//   12 flags, 44 cmd_write, 48 body_slot_stride, 56 cmd_slot_stride,
//   96 cmd_ring_offset, 124 cmd_rejected, 128 起是 body_slots
MemorySegment a = MemorySegment.ofAddress(addr).reinterpret(size);
a.set(ValueLayout.JAVA_INT, 12, 3 << 16);              // 握手：协议版本 3

int  stride = a.get(ValueLayout.JAVA_INT, 56);         // 命令槽步长（64）
int  n      = a.get(ValueLayout.JAVA_INT, 44);         // 已写未排空的命令数
long slot   = a.get(ValueLayout.JAVA_LONG, 96) + (long) n * stride;
a.set(ValueLayout.JAVA_INT, slot, 0);                  // 0 = AddForce
a.set(ValueLayout.JAVA_INT, slot + 4, bodyIndex);      // 竞技场索引，不是 handle
a.set(ValueLayout.JAVA_DOUBLE, slot + 8, fx);
a.set(ValueLayout.JAVA_DOUBLE, slot + 16, fy);
a.set(ValueLayout.JAVA_DOUBLE, slot + 24, fz);
a.set(ValueLayout.JAVA_INT, 44, n + 1);                // 提交

worldStep(world, 1.0 / 60.0);                          // 排空命令 → 步进 → 回写状态
int rejected = a.get(ValueLayout.JAVA_INT, 124);        // 被拒命令累计数，别当 0
```

状态回写用 generation 序列锁（偶数为稳定），位置在槽内 `+8/+16/+24`：

```java
long base = 128 + (long) bodyIndex * a.get(ValueLayout.JAVA_INT, 48);
long g1, g2;
double x, y, z;
do {
    g1 = a.get(ValueLayout.JAVA_LONG, base);
    x  = a.get(ValueLayout.JAVA_DOUBLE, base + 8);
    y  = a.get(ValueLayout.JAVA_DOUBLE, base + 16);
    z  = a.get(ValueLayout.JAVA_DOUBLE, base + 24);
    g2 = a.get(ValueLayout.JAVA_LONG, base);
} while (g1 != g2 || (g1 & 1) != 0);
```

常用命令号：`0` AddForce、`2` SetVelocity、`3` SetPose（位置 + 单位四元数）、`4` ApplyImpulse、`6` WakeUp、`12` AddForceAtPoint、`15` ApplyImpulseAtPoint。同一个编号和布局在 `mps-core` 与 `mps-cosmos` 两个竞技场里完全一致，`mps-test` 有值守测试盯着这条一致性。

### 3. 太空侧：卫星绕地球飞一圈（C ABI / `cosmos.h`）

```c
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "cosmos.h"

int main(void) {
    /* dt = 1 s，8 次求解迭代，1 个 CCD 子步，2 = Yoshida4，1 个 Verlet 子步，无 n 体软化 */
    struct CosmosWorld *w = cosmos_world_create(1.0, 8, 1, 2, 1, 0.0);
    if (!w) return 1;

    cosmos_world_set_central_body(w, 3);       /* 0 = 太阳 … 3 = 地球 … 9 = 海王星；中央天体在世界原点 */
    cosmos_world_add_celestial(w, 3, 4);       /* 地球引力场，球谐展开 4 阶 */

    /* 1 t、7 000 km 圆轨道（约 7.546 km/s）、半径 1 m */
    struct CosmosRigidBodyBuilder *b =
        cosmos_satellite_builder(1000.0, 7.0e6, 0.0, 0.0, 0.0, 7.546e3, 0.0, 1.0);
    uint64_t sat = cosmos_world_insert_body(w, b);   /* 0 = 失败；builder 所有权转移 */
    if (!sat) { cosmos_world_destroy(w); return 1; }

    for (int i = 0; i < 5827; ++i) {                 /* 约一圈（T ≈ 5827 s） */
        int32_t r = cosmos_world_step(w, 1.0);        /* 0 = 正常；负数 = 这一步被跳过 */
        if (r != 0) { printf("step %d skipped (%d)\n", i, r); break; }
    }

    struct Vec3 p;
    if (cosmos_body_translation_out(w, sat, &p) == 1) {
        printf("satellite %.1f %.1f %.1f m, hill %.0f m\n",
               p.x, p.y, p.z, cosmos_hill_radius_for(w, sat, 7.0e6, 0.0));
    }

    const char *path = "/var/tmp/mission.mps";        /* 必须绝对路径 */
    uint32_t rc = cosmos_world_save(w, (const uint8_t *)path, (uint32_t)strlen(path));
    if (rc != 0) printf("save refused: %u\n", rc);    /* 1013 非绝对路径 / 1015 表达不了 */

    cosmos_world_destroy(w);
    return 0;
}
```

步进返回码是有语义的：`0` 成功，`-3` dt ≤ 0，`-4` dt 超过 10 s 上限，`i32::MIN` 是 panic 兜底哨兵（此时错误槽已经写了 `ERR_INTERNAL`）。Java 侧方法名是同一套的驼峰版（`cosmosWorldCreate`、`cosmosWorldInsertBody`、`cosmosWorldStep`、`cosmosBodyTranslationOut`……）。

### 4. 只要公式：Rust 侧离线算（`mps-formula`）

公式层没有世界、没有 Rapier、没有 handle，可以当纯数值库用；非法输入返回 `None` / `Err`，不会悄悄给一个 `NaN`。

```rust
use mps_formula::celestial_data::EARTH_GM;
use mps_formula::spaceflight::{kepler_period, plane_change_delta_v};

let (r_leo, r_geo) = (6_778_137.0, 42_164_000.0);          // 400 km LEO / GEO，单位 m

let period = kepler_period(EARTH_GM, r_leo).expect("r > 0");
let v_leo = (EARTH_GM / r_leo).sqrt();
let dv_plane = plane_change_delta_v(v_leo, 28.5_f64.to_radians()).unwrap();

println!("LEO 周期 {:.1} min，改倾角 28.5° 需要 {:.0} m/s", period / 60.0, dv_plane);
```

同一批公式还有 163 个 `extern "C"` 入口，JVM 可以只装 `mps-ffm` 用 FFM 直接调，不经过世界 API；那几个入口的错误就从 `mps-ffm` 的错误槽读。

### 5. 软体与粒子管线：先开关，再建体（Java）

```java
softPipelineSetPushPop(world, 1);
softPipelineSetStrainLimit(world, 1.05, 0.9, 4);       // limit / omega / iterations
softPipelineSetBudget(world, 200_000, 600_000);        // 每步粒子上限 / 边上限

long rope = softBodyBuildRope(world,
        0, 0, 5, 0, 0, 0,     // 起点 / 终点
        8, 1.0, 1e-5, 4,      // 粒子数 / 单粒子质量 / 柔度 / 迭代
        1, 1, 0, 1);          // pin_start / pin_end / closed / bending

worldStep(world, 1.0 / 60.0);
```

一旦某一步的权威数据超过预算，这一步会关掉管线并计数跳过——单步成本由配置封顶，而不是由场景决定。软体管线已有 JNI 面（`softPipeline*` 一组入口，`crates/mps-test/java/soft-pipeline/` 有真机 fixture）；粒子管线目前只有 C ABI（`fluid_*` 自动走管线，拿到 SoA 云、SIMD 内核和并行 pass），JNI 面还在铺（见 `devlog/POA.md` 的未勾选项）。

### 6. 实战清单（容易被这些绊住）

- **`world_step` 没有返回值**：被拒的步进只看错误槽。`mps-core` 的 `dt` 必须 `0 < dt ≤ 1 s`，`mps-cosmos` 是 `0 < dt ≤ 10 s`。
- **`cosmos` 的中央天体假定在世界原点**：大气阻力、太阳辐射压和后牛顿项都建立在这个前提上；太阳方向另外用 `cosmos_world_set_sun_position` 给。
- **handle 不跨世界**：句柄带活表校验，另一个世界铸造的句柄会被拒绝，而不是读到已释放内存；竞技场里用的是**索引**，不是句柄。
- **四元数**：`SetPose` 里的全零四元数是"保持当前旋转"的哨兵；非单位四元数、非有限参数一律拒绝，不会被悄悄归一化。
- **默认 features 为空**：`anvilkit-bridge` / `relative-force` / `gpu` 的符号不在默认库里，编译能过、加载才炸；`verify` 的 `headers` / `headers-cc` 两步就是为这个存在的。
- **生成物别手改**：`include/*.h`、`crates/mps-web/src/metrics.rs` 都会在 `verify` 里被重新生成并比对。
- **存档要绝对路径**，且读不出来的存档会被明确拒绝，而不是还原成一个看似正常的空世界。

## 构建与验收

```powershell
git submodule update --init --recursive      # 首次 clone：rapier 是子模块
cargo run -p xtask -- verify                  # 唯一的验收入口，一个退出码
cargo run -p xtask -- verify --list           # 列出十步及每步的命令
cargo run -p xtask -- verify --keep-going --skip web-audit
```

| 步骤 | 内容 |
| --- | --- |
| `fmt` | rustfmt，只覆盖 10 个工作区成员（**绝不用 `--all`**：vendored fork 有自己的基线） |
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
- 已知未完成：粒子管线的 JNI 面、`world_step` 的按体分片并行、镜像是否成为默认读路径等，详见 `devlog/POA.md` 的未勾选项。
