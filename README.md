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
| `mps-formula` | 纯公式层：数值进、数值出（经典力学、连续介质、光学、量子、天体、航天……） | 不碰 Rapier、不碰 handle/arena、不持有物理世界 |
| `mps-arena` | 共享内存仲裁协议本身：头部、命令环、分段布局、空洞簿记、命令线格式 | 不含物理、不含 Rapier、不含 handle 类型 —— payload 由 `ArenaSpec` 描述，不由这个 crate 描述 |
| `mps-mode-abi` | 访问模式 bundle 契约：可选模式库发布的描述符（magic、ABI 版本、模式 id、名字、契约版本）以及宿主拒绝它时用的状态码 | 没有行为、没有依赖、自己没有符号 —— 纯类型契约 |
| `mps-core` | 通用刚体世界 + `mps_*` C ABI（软体、粒子、流体、破碎、铰接、查询、事件、共享内存仲裁） | 不把求解器类型送过 ABI |
| `mps-cosmos` | 独立太空世界 + `cosmos_*` C ABI（八级框架、天体引力、轨道、飞行、域/星区格点） | 不依赖 `mps-core` |
| `mps-unsafe` | 给"用 `sun.misc.Unsafe` 直接读仲裁区"的宿主准备的元数据面 + 生成的 Java 访问类（JDK 8 / Android，不用 FFM、不走 downcall） | 不含物理、不含 JNI、自己没有仲裁区 —— 只发布偏移和一对 Java 类 |
| `mps-jni` | JVM 装载的 cdylib（`[lib] name = "mps"`），导出 `Java_org_polaris2023_mps_*` | 不含物理逻辑 |
| `mps-ffm` | ABI 版本探针 + 公式层错误通道 | 不导出 JNI 符号 |
| `mps-test` | 全仓库测试镜像，一个 crate 一个 feature 目录 | 生产代码里不写测试 |
| `mps-web` | Dioxus SSR 文档站（zh-CN / en） | — |
| `mps-build-common` | 三个对外头文件共用的 cbindgen 调用 | — |
| `mps-bindgen-macro` | `#[java_struct]` / `#[java_enum]` 标记，供 `gen-java` 扫描 | 不生成任何运行时代码 |
| `xtask` | 验收门禁与生成器（`verify` / `dump-metrics` / `readme-metrics` / `gen-java` / `web-audit`） | — |

可装载的 GPU 栈：一份纯类型契约、一个分发器、四个设备后端。它们都不是交付库的依赖——和交付库并列编译，运行时才打开（`mps-core` → `mps-gpu` → 某个设备后端），所以没有可用 GPU 的机器照样整机跑 CPU。

| crate | 做什么 | 不做什么 |
| --- | --- | --- |
| `mps-gpu-abi` | 这一栈的 C 契约：符号名、带版本的结构体、设备符号清单 | 不含设备代码，不做分发 |
| `mps-gpu` | 分发器：宿主只打开这一个库，再转发给实际存在的后端 | 自己不干设备活 |
| `mps-wgpu` | wgpu 后端（Vulkan / DX12 / Metal / GLES） | 不碰 rapier 类型，不用 f64 |
| `mps-cuda` | CUDA 后端（NVIDIA）；不链接 CUDA 运行时，自己加载驱动 | 不碰 rapier 类型，不用 f64 |
| `mps-cann` | 昇腾 NPU 后端，走 CANN / AscendCL | 不碰 rapier 类型，不用 f64 |
| `mps-opencl` | OpenCL 1.2+ 后端（老驱动、Kirin / Maleoon GPU） | 不碰 rapier 类型，不用 f64 |

依赖严格单向：`mps-formula` / `mps-mode-abi` / `mps-arena` ← `mps-core` / `mps-cosmos` ← `mps-jni` / `mps-ffm` / `mps-test` / `mps-web`。`mps-cosmos` 不得依赖 `mps-core`；仲裁协议两边都不拥有，所以它单独放在 `mps-arena`。

## 规模（当前快照）

数字由 `cargo run -p xtask -- dump-metrics` 产出（源文件 `crates/mps-web/src/metrics.rs`，禁止手改），会随代码变化；下表由 `cargo run -p xtask -- readme-metrics` 原地同步：

<!-- metrics:begin -->
| 指标 | 数值 |
| --- | --- |
| 工作区 crate | 19 |
| 测试数（`mps-test`，镜像全部 crate） | 2785 |
| `mps-formula` 子模块（学科 + 科学家）/ 公开函数 | 147 / 979 |
| `mps-core` C 导出（`pub extern "C"`） | 1142 |
| `mps-cosmos` C 导出（`cosmos_*`） | 156 |
| `mps-formula` C 导出 | 163 |
| JNI 入口（`MPSNative` 方法） | 940 |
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
## 实战示例

下面都是照着当前头文件与 JNI 面写的，改 ABI 时这些片段要一起动（`xtask verify` 的 `headers-cc` 会先拦住不一致的头文件）。

### 1. 最小闭环：一个球落到地面（Java / JNI）

JNI 符号是 `Java_org_polaris2023_mps_MPSNative_<方法名>`，所以声明 native 方法的类必须正好叫 `org.polaris2023.mps.MPSNative`，包名写错只会在运行期变成 `UnsatisfiedLinkError`。

声明和程序因此分两个文件：`MPSNative.java` **只放声明**（包名 + 类名 + `public static native`，别的一律不放，类名必须正好是 `MPSNative`，否则 `Java_..._MPSNative_<方法名>` 对不上），`MPSTest.java` 放程序本体，用 `import static org.polaris2023.mps.MPSNative.*;` 让不带前缀的调用照样编译，入口是 `org.polaris2023.mps.MPSTest`。`crates/mps-test/java/<scenario>/` 下的九个 JNI smoke fixture 就是这个形状。

```java
// MPSNative.java —— 只有声明：包名 + 类名 + native 声明。
package org.polaris2023.mps;

public final class MPSNative {
    private MPSNative() {}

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
}
```

```java
// MPSTest.java —— 程序本体。静态导入让不带前缀的 native 调用照样编译。
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class MPSTest {
    private static final int DYNAMIC = 0;          // BodyStatus_Dynamic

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
cargo fetch --locked                                     # 首次构建时为离线解析预取依赖
cargo build --release --locked -p mps-jni                 # 产物：[lib] name = "mps"
javac -d out MPSNative.java MPSTest.java                  # 两个文件同包、同目录
java -cp out org.polaris2023.mps.MPSTest "$PWD/target/release/libmps.so"
```

`world_step` 返回 `void`：被拒的步进不会给你返回值，只能从错误槽看（`abiLastErrorCode()`）。错误槽是线程本地的，而且**每个 cdylib 一份**——同时装了 `mps-jni` 和 `mps-ffm`，就要向产生错误的那一个去读。

#### 可直接复制的最小工程

`crates/mps-test/java/quickstart/` 是同一件事的无脚手架版本：`MPSNative.java` 只声明示例用到的 native，`Quickstart.java` 建世界、铺地面、丢一个立方体、步进 60 次后读回 y，最后销毁世界并验证二次销毁被拒。不需要 Maven / Gradle，在仓库根目录执行（把 `<mps.dll>` 换成本机库的绝对路径，Linux / macOS 换成 `libmps.so` / `libmps.dylib`）：

```powershell
cargo fetch --locked
cargo build --locked -p mps-jni
javac -d out crates/mps-test/java/quickstart/org/polaris2023/mps/MPSNative.java crates/mps-test/java/quickstart/org/polaris2023/mps/Quickstart.java
java --enable-preview -cp out org.polaris2023.mps.Quickstart --native "<mps.dll>"
```

输出（末位随构建模式与平台有微小差异；下面的结果在 JDK 21 与 JDK 17 上一致）：

```text
native library: <mps.dll>
mps ABI version: 5
cube y before stepping: 2.0000 m
cube y after 60 steps of 0.016667 s: 0.4998 m
second worldDestroy rejected with ERR_INVALID_ARGUMENT (2)
quickstart ok
```

读位姿走 `rigidBodyGetTranslation`，它返回一个新的 `double[3]`，所以示例既不需要 native 缓冲，也不需要 `java.lang.foreign`；每帧都读姿态的宿主应当改用 out 参数版 `rigidBodyGetTranslationOut` 或共享内存竞技场，省掉每次调用的分配。二次 `worldDestroy` 拿到 `ERR_INVALID_ARGUMENT (2)`：JNI 层在进入 C 之前就拒绝已销毁的句柄，C 宿主直接传死指针时由注册表检查得到同一个错误码。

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
//   96 cmd_ring_offset, 124 cmd_rejected, 152 是 body_slots 基址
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
long base = a.get(ValueLayout.JAVA_LONG, 152) + (long) bodyIndex * a.get(ValueLayout.JAVA_INT, 48);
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

body 槽基址公布在偏移 `152`（`u64`，`mps-core` 为 `176`），所以宿主永远不要硬编码 header 大小；沿用 128 字节 header 的旧式 arena（cosmos 那个）不公布这个字段，对它来说字段不存在，基址隐含为 `128`。

body 槽是 **144 字节**（布局版本 6）：`+88` 的 `user_data` 之后**追加**了朝向四元数 `+96..+128`（`x, y, z, w` 四个 `f64`），四元数之后又**追加**了一个 **flags** 字 `+128`（`u32`），其后再跟 12 字节恒为零的保留区。两步追加都没有移动任何已有字段。所以上面那段循环每帧每个 body 只读一个槽，就把位置、两个速度、角速度、朝向和变更位一起读到了，仍然不需要任何 FFI 调用：

```java
double qx = a.get(ValueLayout.JAVA_DOUBLE, base + 96);
double qy = a.get(ValueLayout.JAVA_DOUBLE, base + 104);
double qz = a.get(ValueLayout.JAVA_DOUBLE, base + 112);
double qw = a.get(ValueLayout.JAVA_DOUBLE, base + 120);
int  flags      = a.get(ValueLayout.JAVA_INT, base + 128);   // bit0 = 变更位
boolean changed = (flags & BODY_SLOT_FLAG_CHANGED) != 0;
```

需要但不常读的逐 body 字段（质量、逆质量、线性/角阻尼、重力倍率、锁定轴位、CCD 与 enabled 标志）不占这个热槽：它们放在一个独立的 **cold 区**，每条记录 64 字节，排在布局最末尾（joint 区之后），基址由 header 的 `body_cold_slots`（偏移 `160`，`u64`）公布，记录步长由 `body_cold_slot_stride`（偏移 `168`，`u32`，`mps-core` 为 `64`）公布。因此每帧的循环只碰 144 字节的 body 槽，只有当宿主真的想要某个冷字段时才付第二次寻址的代价：

```java
long coldBase   = a.get(ValueLayout.JAVA_LONG, 160);   // 0 = 这个 arena 没有 cold 区
int  coldStride = a.get(ValueLayout.JAVA_INT, 168);
long cold       = coldBase + (long) bodyIndex * coldStride;
// cold + 0  generation(u64)  +8  handle(u64)      +16 mass            +24 inv_mass
//      +32 linear_damping     +40 angular_damping  +48 gravity_scale  +56 locked_axes(u32)
//      +60 flags(u32: bit0 ccd_enabled, bit1 enabled, bit2 changed)
```

### 2a. 逐 body 变更检测：这个 body 的载荷相对上一帧变了吗？

`flags` 的 bit0（`BODY_SLOT_FLAG_CHANGED`，取值 `1`）表示本帧发布的载荷是否与**上一个已发布帧**携带的载荷不同：只要有任何载荷字节不同就置 1，逐字节完全相同就清 0。bit1..bit31 保留，恒为 0，flags 字之后的 12 字节也恒为 0。

它是怎么算出来的，以及为什么不多占一块内存：arena 只有**一块**区域，槽里现有的字节**就是**上一帧发布出去的载荷。所以写者在 (1) 把槽当前的载荷读进一个小的栈上缓冲区，(2) 与它即将写入的载荷比较，(3) 再进 seqlock（generation 置为奇数）、写入载荷与算出的这一位、退出。这一位永远和它所描述的载荷在同一个 generation 窗口内发布，宿主在自己两次 generation 读之间读到的那一位和那份载荷必然属于同一帧。

语义必须说清，因为最自然的读法是错的：这一位的意思是"与我正在读的这一帧的**前一帧**不同"。**宿主绝不能把 bit0 理解成"这个 body 动过"，也不能理解成"变过"。** 比较覆盖每一个载荷字节，所以一个动过又回到相同比特的 body 会读到 `0`，而一个 `user_data`、`body_type` 或 sleeping 字变了但没动过的 body 会读到 `1`。只要载荷在重复，这个 body 就一直报 `0` —— 这正是这一位有用的原因。

宿主侧的好处就是全部意义所在：渲染器、物理调试视图或 GPU 上传器可以**跳过所有这一位为 `0` 的 body 的上传**，因为它手里已有的字节就是槽里的字节 —— 不用重传、不用在宿主侧做 diff、arena 里也不用多存一份。

body cold 记录用它本来就有的 flags 字承载同一个答案，作为 bit2（`BODY_COLD_FLAG_CHANGED`，取值 `4`；bit0 是 `ccd_enabled`，bit1 是 `enabled`）。既不需要新字段也不需要新字节，算法也完全相同，只是针对 cold 记录自己的字节。因为比较本身排除了 flags 字，所以单独翻转 `ccd_enabled` 或 `enabled` **不会**置这一位 —— 需要时请自行比较这两个位。

碰撞体槽现在也有同样的位（布局版本 7）：每条碰撞体记录 **96 字节**，原来的 80 字节字段一个都没动，`+80` 处**追加**了 flags 字（bit0 = `COLLIDER_SLOT_FLAG_CHANGED`），其后 12 字节保留区恒为 0；槽步长同样从 header 偏移 `52` 读，不要写死 80。joint 记录没有变长，仍是 128 字节：它本来就有 flags 字，这次在里面追加了 bit2（`JOINT_FLAG_CHANGED`），含义与 body 槽的 bit0 完全相同。

body 槽的 bit0、碰撞体槽的 bit0、joint 记录的 bit2 这三个 change 位（cold 记录的 bit2 也是同一条）共用同一条定义：**与"你正在读的这一帧的前一帧"不同** —— 既不是"曾经变过"，也不是"动过"。

槽步长与 cold 步长每次从 header 读（偏移 `48` / `168`），不要写死：布局版本 5 把 body 槽从 96 加宽到 128、header 从 160 加宽到 176，布局版本 6 又把 body 槽从 128 加宽到 144（那个 flags 字），硬编码旧数字只会静默读到错位的字节。

**cosmos** 竞技场自布局版本 5 起发布同样这两个字，但用**它自己的偏移**：跨槽帧代数在 header 偏移 `112`，body 槽的变更位在槽偏移 `152`（`flags` 字 bit0，`MPS_COSMOS_BODY_SLOT_FLAG_CHANGED`）。请按头文件导出的常量读这两个位置，别套 `mps-core` 的数字——两个 flavour 共享的是同一个纪律和同一个含义，不是同一组偏移。凡 flush 正在发布期间该代数为奇数、竞技场稳定时为偶数，所以宿主在两次槽读取**之前**与**之后**各读一次，读到奇数或前后不等就重读；变更位表示该 body 的载荷是否与**紧邻上一帧**不同，因此渲染器可以跳过所有这一位为 `0` 的 body 的上传。
常用命令号：`0` AddForce、`2` SetVelocity、`3` SetPose（位置 + 单位四元数）、`4` ApplyImpulse、`6` WakeUp、`12` AddForceAtPoint、`15` ApplyImpulseAtPoint。同一个编号和布局在 `mps-core` 与 `mps-cosmos` 两个竞技场里完全一致，`mps-test` 有值守测试盯着这条一致性。

### 2b. 超过一次映射的 arena（分段映射）

`java.nio.ByteBuffer` 用 `int` 做下标，所以单次映射永远不可能超过 2 GiB —— 这是 JDK 的性质，不是引擎的上限。需要更大的 arena 就是**一个逻辑 arena 切成若干个 1 GiB 的段**，宿主逐段映射。逻辑布局一点没动：header 偏移、槽位步长、命令协议全都保持不变；只要 arena 装得进一段，`worldGetArenaDirectByteBuffer` 拿到的仍然是整块。

```java
public static native long worldGetArenaSegmentCount(long world);
public static native long worldGetArenaSegmentAddress(long world, int index);
public static native long worldGetArenaSegmentSize(long world, int index);          // <= MPS_CORE_ARENA_SEGMENT_BYTES
public static native long worldGetArenaSegmentLogicalStart(long world, int index);
public static native long worldGetArenaSegmentBodyBase(long world, int index);      // 该段首个 body 槽
public static native long worldGetArenaSegmentBodyCapacity(long world, int index);
public static native long worldGetArenaSegmentHandleBase(long world, int index);
public static native long worldGetArenaSegmentHandleCapacity(long world, int index);

long count = worldGetArenaSegmentCount(world);
MemorySegment[] segments = new MemorySegment[(int) count];
long[] logicalStart = new long[(int) count];
for (int i = 0; i < count; i++) {
    segments[i] = MemorySegment.ofAddress(worldGetArenaSegmentAddress(world, i))
            .reinterpret(worldGetArenaSegmentSize(world, i));
    logicalStart[i] = worldGetArenaSegmentLogicalStart(world, i);   // 它在逻辑布局里的起点
}
```

每个访问单元都完整地落在一段之内：切点只落在区域边界或该区域步长的整数倍上，因此 body 槽、命令槽、碰撞体槽、事件槽、handle 表项都不会被切成两半。`worldGetArenaSegmentBodyBase` / `..._BodyCapacity` 直接把每段的 body 区间交给宿主，宿主不需要自己重算这套算术。header `flags` 的第 0 位（`MPS_CORE_ARENA_FLAG_SEGMENTED`）标记"需要多段映射"；`MPS_CORE_ARENA_SEGMENT_BYTES`（1 GiB）与 `MPS_CORE_ARENA_MAX_SEGMENTS`（1024）界定上限，各容量上限为 1e8 槽，`MPS_CORE_MAX_ARENA_TOTAL_BYTES` 也从 256 MiB 的硬顶变成 1 TiB 的总量。cosmos arena 完全对齐（`cosmos_world_get_shared_arena_segment_*` / `cosmosWorldGetSharedArenaSegment*`）。

### 2c. 装的是哪种访问模式？（可选的 bundle 库）

bundle 是两层，不是一句"编译期不做取舍"：

1. **运行期协商与拒绝**（原本只有这一层）：一次部署 = `mps` 加上（可选的）一到两个**模式库**，放在宿主库旁边，宿主在运行期去问它 —— 和 GPU 那套同构；
2. **构建期裁剪**：`mps-core` 的 `arena` feature（**默认开启**，所以现有构建一个字都不变）决定宿主库里**有没有** arena 实现。`--no-default-features` 编出来的宿主没有发布器、命令环、分段机制和槽写入器，只剩那 15 个 `world_*arena*` 符号按文档拒绝。

这不是"感觉小了"，是量出来的（本仓库、Windows、release + strip + thin LTO）：`cargo build -p mps-jni --release` = **9,242,624 字节**，`cargo build -p mps-jni --release --no-default-features` = **9,191,936 字节**，差 **50,688 字节（约 0.55%）**；dev profile 是 17,486,848 → 17,419,776，差 67,072 字节。省掉的不是整个 `mps-arena`：那个 crate 是两份 arena 共用的**协议**，`mps-cosmos` 有自己的 arena，所以它仍然在库里；走掉的是 `mps-core` 这一份实现（`SharedPhysicsArena`：命令 drain、body/collider/joint 槽写入、力报表、积分参数、分段规划）。

| 宿主旁边放了什么 | 宿主可以走哪条路 |
| --- | --- |
| 只有 `mps` | 经典 FFI 回读：每个值一次 JNI 调用。完备，处处可用 |
| `mps` + `mps-arena` | **arena 模式**：每个 world 映射一块缓冲区，整帧从缓冲里读 |
| `mps`（`--no-default-features`）+ `mps-arena` | **仍然只有经典 FFI 回读**：库在，宿主没编入 arena，于是明确拒绝并报 `ERR_UNSUPPORTED`，不会假装可用 |
| `mps` + `mps-unsafe` | **Unsafe 模式**：同一块 arena，走 `sun.misc.Unsafe`（不需要 `java.lang.foreign`） |
**到底是谁在写槽。** 这个库已经不只是"描述符 + 拒绝"了：`mps-arena` 导出 `mps_arena_publish_frame_v1`，用一个回调表从主机接收一串普通记录，然后发布整帧——每个槽的 seqlock 窗口、变更位、body 计数和帧代数全由它写。库永远看不到 `PhysicsWorld`；世界所有权仍在主机，主机只负责把刚体转换成那些记录。正因如此，"把 publisher 从主机里裁掉、放进库里"才是一个打包选择而不是重写。这句话有两个边界：契约覆盖的是**热 body 槽与 body 计数**，不含 collider、joint、cold 记录、event ring、force report 和 handle 表——那些仍由主机自己发布；而且委托的一步会开**两个**发布窗口而不是一个（`PUBLICATION_WINDOWS_PER_STEP`），想同时读两类区域的读方必须跨两个窗口读。两条路径产出的 body 槽逐字节相同有测试钉住，所以这是事实而不是声明。
| `mps` + 两者 | 两种模式都可用；它们是叠加关系，不是二选一 |

裁掉之后必须是**明确的拒绝**，不是假的成功。未编入 arena 的宿主库里：

| 调用 | 返回 |
| --- | --- |
| `worldCreateSharedArena` | `false`，`lastErrorCode() = ERR_UNSUPPORTED`（5），两个 out 参数不动 |
| `worldDestroySharedArena` / `worldResetSharedArenaEvents` | `void`，什么也不做，`lastErrorCode() = ERR_UNSUPPORTED` |
| `worldGetSharedArenaAddress` / `...Size` / `...SegmentAddress` / `...SegmentSize` / `...SegmentLogicalStart` | `0` |
| `worldGetSharedArenaDropped` / `...RejectedCommands` / `...SegmentCount` / `...SegmentBodyCapacity` / `...SegmentHandleCapacity` | `0` |
| `worldGetSharedArenaSegmentBodyBase` / `...HandleBase` | `0`（不是 `u32::MAX`，那个值留给"这一段没有 body 槽"） |

"地址为 0 + 段数为 0"依旧是宿主要处理的普通情况（还没建 arena 的宿主就是这样），所以**区分"没建 arena"和"根本没编入 arena"的是 `lastErrorCode()` 与 `worldCreateSharedArena` 的返回值**。想提前问也可以：FFM 探测库里的 `abi_supports_arena()` 直接回答这个构建事实（默认构建返回 1，裁剪构建返回 0）。

同一件事把模式探测也改对了：**可用 = 编入了 且 库在场**。以前"库在场"就等于"模式可用"，于是"裁剪过的宿主 + 旁边放着 `mps_arena.dll`"会宣传一个它服务不了的模式。现在这种组合下 `modesEnabled()` 不会置那一位、`modeAvailable()` 返回 `false`；报告里每个模式多一个 `compiled` 字段，并给出与"没找到库"不同的 `RESOLUTION_NOT_COMPILED`（7）——"文件在，但这个宿主不是按它编的"。宿主甚至不去 dlopen 那个文件：它已经知道答案，没必要为此跑别人的初始化代码。

```java
public static native int modesEnabled();          // 位掩码：1 << modeId，0 = 只有经典 FFI
public static native boolean modeAvailable(int mode);
public static native int modeContractVersion(int mode);   // 不可用时返回 0

int ARENA  = 1;
int UNSAFE = 2;

int modes = modesEnabled();
if ((modes & (1 << ARENA)) != 0 && modeContractVersion(ARENA) == 1) {
    // 走共享内存 arena：每帧一次调用，所有值从缓冲区读。
} else if ((modes & (1 << UNSAFE)) != 0) {
    // 同一块 arena，用 sun.misc.Unsafe 读（JDK 8 / Android）。
} else {
    // 经典 FFI 回读。永远正确，也是最慢的一条。
}
```

探测顺序：先在**宿主库自己所在的目录**里找 `mps-arena.dll` / `mps_arena.dll`（`mps-unsafe` 同理），也就是说 Windows 上用 `GetModuleHandleExW`、unix 上用 `dladdr` —— 不是 `current_exe()`，那拿到的是 JVM 自己；然后在 `MPS_MODE_PATH` 列出的目录里按顺序找；到此为止。它绝不会把裸文件名交给加载器：裸名会走操作系统的搜索路径，可能把宿主和另一个版本的引擎配到一起。只有在导出了该模式自己的描述符符号（arena 是 `mps_arena_mode_descriptor_v1`，unsafe 是 `mps_unsafe_mode_descriptor_v1`，两个名字不同所以两个库可以链进同一个二进制）、并且该描述符通过了版本/模式/名称检查（`mps-mode-abi`）时，库才会被接受；其余情况一律拒绝并报告，不猜。找不到文件不是错误：那意味着这次部署走经典路径，`lastErrorCode()` 不会被动过。

加载是纯增量：描述符里的契约版本就是宿主在信任其后的符号之前要比对的东西；宿主会把库一直保持加载到进程结束，所以它交出去的指针永远不会比代码活得久。线格式、状态码和 bundle 模型本身写在 `mps-mode-abi` 的文档里。

### 3. 太空侧：卫星绕地球飞一圈（Java / JNI）

```java
public static native long cosmosWorldCreate(double dt, int solverIterations, int ccdSubsteps,
        int orbitIntegration, int verletSubsteps, double nBodySofteningSq);
public static native boolean cosmosWorldSetCentralBody(long world, int celestialId);
public static native int cosmosWorldAddCelestial(long world, int celestialId, int maxShDegree);
public static native long cosmosSatelliteBuilder(double mass, double px, double py, double pz,
        double vx, double vy, double vz, double radius);
public static native long cosmosWorldInsertBody(long world, long builder);
public static native int cosmosWorldStep(long world, double dt);
public static native int cosmosBodyTranslationOut(long world, long body, long outTranslation);
public static native int cosmosWorldSave(long world, byte[] path);
public static native void cosmosWorldDestroy(long world);

// dt = 1 s，8 次求解迭代，1 个 CCD 子步，2 = Yoshida4，1 个 Verlet 子步，无 n 体软化
long world = cosmosWorldCreate(1.0, 8, 1, 2, 1, 0.0);
if (world == 0) throw new IllegalStateException("cosmos world: " + abiLastErrorCode());

cosmosWorldSetCentralBody(world, 3);       // 0 = 太阳 … 3 = 地球 … 9 = 海王星；中央天体在世界原点
cosmosWorldAddCelestial(world, 3, 4);      // 地球引力场，球谐展开 4 阶

// 1 t、7 000 km 圆轨道（约 7.546 km/s）、半径 1 m
long satellite = cosmosWorldInsertBody(world,
        cosmosSatelliteBuilder(1000.0, 7.0e6, 0.0, 0.0, 0.0, 7.546e3, 0.0, 1.0));
if (satellite < 0) throw new IllegalStateException("insert: " + abiLastErrorCode());

try (Arena arena = Arena.ofConfined()) {
    MemorySegment p = arena.allocate(24);
    for (int i = 0; i < 5827; i++) {                  // 约一圈（T ≈ 5827 s）
        int r = cosmosWorldStep(world, 1.0);           // >0 = 推进的毫秒数（1 s → 1000）；<0 = 这一步被跳过
        if (r < 0) { System.out.println("step " + i + " skipped (" + r + ")"); break; }
    }
    cosmosBodyTranslationOut(world, satellite, p.address());
    System.out.printf("satellite %.1f %.1f %.1f m%n",
            p.get(ValueLayout.JAVA_DOUBLE, 0),
            p.get(ValueLayout.JAVA_DOUBLE, 8),
            p.get(ValueLayout.JAVA_DOUBLE, 16));
}

byte[] path = "/var/tmp/mission.mps".getBytes(java.nio.charset.StandardCharsets.UTF_8);  // 必须绝对路径
int rc = cosmosWorldSave(world, path);              // 1013 非绝对路径 / 1015 表达不了
if (rc != 0) System.out.println("save refused: " + rc);

cosmosWorldDestroy(world);
```

步进返回码有语义，而且**成功不是 0**：正数 = 这一步实际推进的**毫秒数**（`dt = 1 s` → `1000`，`dt = 10 s` → `10000`），`-1` = 被拆成多个子步，`-2` = dt 非有限，`-3` = dt ≤ 0，`-4` = dt 超过 10 s 硬上限，`i32::MIN` 是 panic 兜底哨兵（此时错误槽已经写了 `ERR_INTERNAL`）。所以判失败要写 `r < 0`，不要写 `r != 0`。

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

### 5. 管线：先开关，再建体（Java）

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

一旦某一步的权威数据超过预算，这一步会关掉管线并计数跳过——单步成本由配置封顶，而不是由场景决定。软体与粒子管线现在都有完整的 JNI 面（`softPipeline*`、`fluid*` / `particlePipeline*`），下面的实战项目就是用它做的。
### 6. 查询：向下打射线找地面（并排除自己）

`RayHit` 是 48 字节的 `repr(C)`：`collider@0`（u64）、`time_of_impact@8`（f64）、`normal@16`（3×f64）、`feature@40`（u32）。滤波器里最常用的是"排除自己所在的刚体"，否则射线第一下就打在自己身上。

```java
public static native long queryCastRay(long world, double ox, double oy, double oz,
        double dx, double dy, double dz, double max_toi, int solid,
        int flags, int memberships, int filter, int use_groups,
        long exclude_collider, int use_exclude_collider,
        long exclude_rigid_body, int use_exclude_rigid_body, long out_hit);

MemorySegment hit = arena.allocate(48);                 // RayHit
long collider = queryCastRay(world,
        0, 2, 0,  0, -1, 0, 100,                        // 从 (0,2,0) 向下打 100 m
        1,                                              // solid = 1
        0, 0, 0, 0,                                     // flags = 0，groups 忽略
        0, 0,                                           // 不排除碰撞体
        myBody, 1,                                      // 排除自己所在刚体
        hit.address());

if (collider > 0) {
    double toi = hit.get(ValueLayout.JAVA_DOUBLE, 8);   // 命中距离（m）
    System.out.printf("地面在 y = %.3f，碰撞体 %d%n", 2 - toi, collider);
}
```

`flags` 是 rapier 的 `QueryFilterFlags` 位集（排固定体 / 运动学 / 动态体 / 传感器等），`memberships`/`filter` 是碰撞组，`use_groups` 关掉时两者被忽略。同一套滤波参数在 `queryCastRay`、`queryCastShape`、`queryProjectPoint`、`queryIntersect*` 上通用。

### 7. 角色：第三人称可控角色（自动上台阶、贴地、受限坡度）

角色体是第三种体类型，**用密集 id 而不是 handle**：`characterBodyCreate` 返回的 `long` 就是那个 id，后面所有调用都按 `int id` 传。

```java
long id = characterBodyCreate(world,
        2 /* CapsuleY */, 0.9 /* half_height */, 0.35 /* radius */, 0, 0,
        0, 1, 0);                                        // 出生点
int cid = (int) id;

characterBodySetAutostep(world, cid, 1, 0.35, 0.2, 0);            // 台阶高 0.35 m
characterBodySetSnapToGround(world, cid, 1, 0.5);                 // 下坡不飘
characterBodySetSlopeAngles(world, cid, Math.toRadians(50), Math.toRadians(40)); // 爬 / 滑
characterBodySetSlide(world, cid, 1);

MemorySegment mv = arena.allocate(32);               // EffectiveCharacterMovement
boolean grounded = characterBodyMove(world, cid, dx, dy, dz, dt, mv.address());
if (grounded && jumpPressed) characterBodyMove(world, cid, 0, 0.45, 0, dt, mv.address());
```

`characterBodyMove` 的返回值就是"当前是否接地"，出参里带本次实际位移和是否正在沿坡下滑。角色移动**不走 solver**：需要推动别的刚体时，再调 `characterBodySolveImpulses(world, cid, dt, characterMass)`。

### 8. 载具：射线车（4 轮 + 悬挂 + 发动机）

```java
long car = vehicleControllerCreate(world,
        1 /* Cuboid */, 1.0, 0.3, 2.0, 0,                // 底盘半长
        0, 20, 0);                                       // 出生点
int vid = (int) car;

for (double x : new double[] {-0.9, 0.9})
    for (double z : new double[] {-1.5, 1.5})
        vehicleControllerAddWheel(world, vid,
                x, 0, z,          // 悬挂连接点（底盘局部坐标）
                0, -1, 0,         // 悬挂方向（向下）
                0, 0, -1,         // 轮轴方向
                0.3,              // 悬挂剩余长度
                0.4,              // 轮半径
                24.0, 0.8, 0.8,   // 刚度 / 压缩阻尼 / 回弹阻尼
                1.5,              // 侧向摩擦
                0.3,              // 悬挂最大行程
                6000.0,           // 悬挂最大力
                0.5);             // 侧向刚度

vehicleControllerSetEngineForce(world, vid, 0, 1200);  // 每轮单独控制
vehicleControllerSetSteering(world, vid, 0, Math.toRadians(6));
vehicleControllerUpdate(world, vid, dt);               // 每帧注入悬挂/轮胎力
worldStep(world, dt);
```

`vehicleControllerUpdate` 只负责把力注入世界，真正的积分还是 `worldStep`。这套车是**射线车**：轮子靠向下打射线找地面，所以需要真实重力（不能 `gravity_scale = 0`）和真实地形碰撞体，空中会走静态载荷回退。

### 9. 触发区：门口的一次性事件

```java
long zone = sensorZoneCreate(world,
        1 /* Cuboid */, 1.5, 1.0, 0.2, 0,                // 一块门形区域
        0, 1, 0);
int zid = (int) zone;

sensorZoneSetEdge(world, zid, 1);        // 只在"刚进入"的那一次触发

// 每帧
worldStep(world, dt);
if (sensorZonePoll(world, zid) && sensorZoneIsTriggered(world, zid)) {
    int n = sensorZoneContactCount(world, zid);
    sensorZoneGetContacts(world, zid, contacts.address(), n);   // ColliderHandleRaw 数组
    sensorZoneConsume(world, zid);       // 消费掉这次事件，避免重复处理
}
```

边沿模式 + `consume` 是唯一可靠的一次性用法：不消费的话同一次进入会在后续 poll 里继续可见。

### 10. 破碎：Voronoi 预切块 + 接触力自动崩解

```java
// 破碎体：一个立方体按 Voronoi 种子切成碎块
MemorySegment seeds = arena.allocate(24L * seedCount);            // Vec3 数组
MemorySegment material = arena.allocate(40);                      // FractureMaterial
material.set(ValueLayout.JAVA_DOUBLE, 0, 50e9);                   // youngs_modulus
material.set(ValueLayout.JAVA_DOUBLE, 8, 0.25);                   // poisson_ratio
material.set(ValueLayout.JAVA_DOUBLE, 16, 1.2e6);                 // fracture_toughness
material.set(ValueLayout.JAVA_DOUBLE, 24, 120.0);                 // surface_energy
material.set(ValueLayout.JAVA_DOUBLE, 32, 2500.0);                // density

long glass = fractureMeshBodyCreateWithVoronoi(world,
        1 /* Cuboid */, 0.5, 1.0, 0.02, 0, 0, 5, 0,                 // 一块玻璃
        -0.5, -1.0, -0.02, 0.5, 1.0, 0.02,                          // 破碎包围盒
        seeds.address(), seedCount,
        material.address(),
        1 /* connect_fragments */, 0.0 /* edge_shrink */);

fractureMeshBodySetTrigger(world, (int) glass, 1 /* 应力强度 */, 1.0e6);

// 每帧落完步之后：谁被打碎了自己会碎，返回碎掉的 id
int broken = worldAutoFractureFromContactForces(world, 1.0, idsBuffer.address(), 64);
```

触发模式：`0` 手动（`fractureMeshBodyTrigger`）、`1` 应力强度、`2` Griffith 能量判据、`3` 疲劳（累计损伤到 1.0）。自动崩解会读接触力队列 —— 单消费者语义，读完即清空。

### 11. 体素地形：`byte[]` 区块 → 静态碰撞体

```java
byte[] chunk = new byte[16 * 16 * 16];     // 0 = 空，非 0 = 实体
long cb = colliderBuilderCreateVoxelBytes(chunk,
        16, 16, 16,                        // 三轴格数
        0.5, 0.5, 0.5,                     // 单格尺寸（m）
        ox, oy, oz,                        // 区块原点
        0 /* mode */, 0 /* dynamic_body */, 0, 0);
long ground = worldInsertCollider(world, colliderBuilderBuild(cb));   // 静态：不挂父体
```

`byte[]` 会按 `size_x * size_y * size_z` 做长度校验：短数组直接拒绝（`ERR_INVALID_ARGUMENT`），不会被越界走。软体要挖块用 `softBodyVoxelDig`，粒子和地形的联动用 `softGranularLinkVoxelDig`。

### 12. 事件流：碰撞与接触力（环形缓冲批量取）

```java
worldInitCollisionEventRing(world, 4096);
worldInitContactForceEventRing(world, 1024);

// 每帧
worldStep(world, dt);

MemorySegment ev = arena.allocate(32L * 256);                     // CollisionEventRecord = 32 B
int n = worldDrainCollisionEventRing(world, ev.address(), 256);
for (int i = 0; i < n; i++) {
    long base = i * 32L;
    boolean started = ev.get(ValueLayout.JAVA_BYTE, base) != 0;    // started / stopped
    long c1 = ev.get(ValueLayout.JAVA_LONG, base + 8);
    long c2 = ev.get(ValueLayout.JAVA_LONG, base + 16);
    boolean sensor = ev.get(ValueLayout.JAVA_BYTE, base + 24) != 0;
}
```

`CollisionEventRecord` 32 字节：`started@0`(u8)、`collider1@8`、`collider2@16`、`sensor@24`、`removed@25`。接触力事件是 80 字节一条，除了两个碰撞体还带合力、合力大小、最大力方向和最大力大小——做"砸坏了没有"这类判定就用它。门槛可以先在 `colliderBuilderSetContactForceEventThreshold` 里设好，别把每一帧的接触都灌到 Java 里。

### 13. 存档与回放：录帧、导出、冷启动

```java
debugRecordingStart(world, 600);       // 环形缓冲，满了丢最老的帧
// 每帧落完步之后:
debugRecordingCapture(world);          // 没在录制时是 no-op，可以无条件调用
debugRecordingStop(world);             // 返回保留的帧数

MemorySegment blob = arena.allocate(8L * blobSlotsF64);
int written = debugRecordingExport(world, blob.address(), blobSlotsF64);
// blob 头两个槽是 [frame_count, f64_per_frame_max]，逐帧带 MPSDR01 魔数
```

`cosmos_world_save` / `cosmos_world_load` 是另一条路，而且语义是"**成为那个世界**"，不是合并：读档会清掉现有的帧图、体和引力源，句柄不会和旧世界混在一起。`mps-core` 这一侧只有内存快照（`world_body_snapshot` / `world_dynamic_body_snapshot`）加录帧回放，文件归档在 `mps-cosmos`。录帧适合做确定性复现，归档适合做关卡和任务存档。

### 14. 实战清单（容易被这些绊住）

- **`world_step` 没有返回值**：被拒的步进只看错误槽。`mps-core` 的 `dt` 必须 `0 < dt ≤ 1 s`，`mps-cosmos` 是 `0 < dt ≤ 10 s`；`cosmosWorldStep` 成功返回**毫秒数**（不是 0），失败才是负数。
- **`cosmos` 的中央天体假定在世界原点**：大气阻力、太阳辐射压和后牛顿项都建立在这个前提上；太阳方向另外用 `cosmos_world_set_sun_position` 给。
- **handle 不跨世界**：句柄带活表校验，另一个世界铸造的句柄会被拒绝，而不是读到已释放内存；竞技场里用的是**索引**，不是句柄。
- **两套 id 别混**：刚体/碰撞体用 handle（u64），角色体、载具、触发区、破碎体、软体、流体一律用密集 id（int）；把 handle 当 id 传只会得到 `ERR_NOT_FOUND`。
- **`shape_type` 是整数编码**：`0` Ball(a=半径)、`1` Cuboid(a,b,c=半长)、`2` CapsuleY(a=半高,b=半径)、`3/4` CapsuleX/Z、`5` Cylinder、`6` RoundCylinder、`7` Cone、`8` RoundCone、`9` RoundCuboid(第四个参数是圆角)。
- **四元数**：`SetPose` 里的全零四元数是"保持当前旋转"的哨兵；非单位四元数、非有限参数一律拒绝，不会被悄悄归一化。
- **事件环形缓冲要先 init**：没调 `worldInit*EventRing` 就 drain，拿到的是 0 条，而且不是错误。
- **默认 features 不是空集**：宿主库默认启用 `arena`，可选桥接功能和 `mps-core` 的 `profiler` 仍默认关闭。`anvilkit-bridge` / `relative-force` 的符号不在默认库里，编译能过、加载才炸；`verify` 的 `headers` / `headers-cc` 两步就是为这个存在的。`--no-default-features` 不会删除已发布的 arena 入口，而是让调用明确返回 `ERR_UNSUPPORTED`。
- **生成物别手改**：`include/*.h`、`crates/mps-web/src/metrics.rs` 都会在 `verify` 里被重新生成并比对。
- **存档要绝对路径**，且读不出来的存档会被明确拒绝，而不是还原成一个看似正常的空世界。
## 实战教学：八个太阳系模拟（Java）

七个用 `mps-cosmos` 做的教学示范：**示范一**八颗行星放进日心系跑一天，**示范二**地月系统 + Hill 球，**示范三/四**双星与三体恒星系统各带一次弹弓，**示范五**用一条 112 字节的描述派生整条小行星带，**示范六**是"一次穿越、两次助推"的连环弹弓，**示范七**是 N 颗恒星成环的预演，**示范八**是"后羿射日"：十个太阳、九支箭、一颗行星重新演化。前七个只用到同一小组调用：设中央天体 → 注册引力源/登记 n 体质量 → 插入天体 → 每 10 s 推一步 → 读回位置与速度。

两个示范共用的 native 声明（类名必须正好是 `org.polaris2023.mps.MPSNative`）：

```java
public static native long cosmosWorldCreate(double dt, int solverIterations, int ccdSubsteps,
        int orbitIntegration, int verletSubsteps, double nBodySofteningSq);
public static native void cosmosWorldDestroy(long world);
public static native int cosmosWorldStep(long world, double dt);
public static native boolean cosmosWorldSetCentralBody(long world, int celestialId);
public static native int cosmosWorldAddCelestial(long world, int celestialId, int maxShDegree);
public static native int cosmosWorldAddMoon(long world, int moonIndex);
public static native long cosmosSatelliteBuilder(double mass, double px, double py, double pz,
        double vx, double vy, double vz, double radius);
public static native long cosmosWorldInsertBody(long world, long builder);
public static native int cosmosBodyTranslationOut(long world, long body, long outTranslation);
public static native int cosmosBodyLinvelOut(long world, long body, long outVelocity);
public static native boolean cosmosWorldAddNBody(long world, long body, double mass);
public static native double cosmosHillRadiusFor(long world, long body, double semiMajorAxis, double eccentricity);
public static native int abiLastErrorCode();
```

### 示范一：日心系八行星，一天一帧

要教的四件事：

1. **中央天体放原点**：`cosmosWorldSetCentralBody(world, 0)` 把太阳放在原点，`cosmosWorldAddCelestial(world, 0, 0)` 注册太阳引力场（球谐 0 阶 = 只取 GM）。行星就绕着原点转，坐标不会因为日心距离大而损失精度。
2. **用近日点初始条件插入**：给定半长轴 `a` 和偏心率 `e`，近日点距离 `r_p = a(1-e)`，近日点速度由 vis-viva 给出 `v_p = sqrt(GM(1+e)/r_p)`。这是最省事的"把真实轨道数据变成初值"的办法。
3. **一步最多 10 s**：`dt` 硬上限 10 s，所以"一天"就是 8640 次调用。想省 Java 侧循环可以用 `cosmosWorldStepN(world, 10.0, 8640)`，但注意它的返回约定不同：**0 = 成功，1/2/3 = 非有限 / ≤0 / 超上限**。
4. **成功返回毫秒数**：`cosmosWorldStep` 成功返回 `10000`（10 s），不是 0；只有 `< 0` 才是被跳过。

```java
final double GM_SUN = 1.32712440018e20;          // m³/s²
double[][] planets = {                            // a (m), e, mass (kg), radius (m)
    {5.7909e10, 0.2056, 3.301e23, 2.44e6},        // 水星
    {1.08209e11, 0.0068, 4.867e24, 6.05e6},       // 金星
    {1.49598e11, 0.0167, 5.972e24, 6.37e6},       // 地球
    {2.27939e11, 0.0934, 6.417e23, 3.39e6},       // 火星
    {7.7857e11, 0.0489, 1.898e27, 7.00e7},        // 木星
    {1.43353e12, 0.0565, 5.683e26, 5.82e7},       // 土星
    {2.87246e12, 0.0457, 8.681e25, 2.54e7},       // 天王星
    {4.49506e12, 0.0113, 1.024e26, 2.46e7},       // 海王星
};

long world = cosmosWorldCreate(10.0, 8, 1, 2 /* Yoshida4 */, 1, 0.0);
cosmosWorldSetCentralBody(world, 0);
cosmosWorldAddCelestial(world, 0, 0);

long[] bodies = new long[planets.length];
for (int i = 0; i < planets.length; i++) {
    double a = planets[i][0], e = planets[i][1];
    double rp = a * (1.0 - e);                      // 近日点距离
    double vp = Math.sqrt(GM_SUN * (1.0 + e) / rp); // 近日点速度
    bodies[i] = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
            planets[i][2], rp, 0, 0, 0, vp, 0, planets[i][3]));
}

long advancedMs = 0;
for (int s = 0; s < 8640; s++) {                    // 一天 = 86400 s / 10 s
    int r = cosmosWorldStep(world, 10.0);
    if (r < 0) {                                    // 被跳过：看错误槽
        System.out.println("skipped: " + r + " err=" + abiLastErrorCode());
        break;
    }
    advancedMs += r;                                // 成功时返回毫秒数
}
System.out.printf("推进了 %.2f 小时%n", advancedMs / 3.6e6);

String[] names = {"水星", "金星", "地球", "火星", "木星", "土星", "天王星", "海王星"};
try (Arena arena = Arena.ofConfined()) {
    MemorySegment p = arena.allocate(24);           // Vec3
    for (int i = 0; i < bodies.length; i++) {
        cosmosBodyTranslationOut(world, bodies[i], p.address());
        double x = p.get(ValueLayout.JAVA_DOUBLE, 0);
        double y = p.get(ValueLayout.JAVA_DOUBLE, 8);
        System.out.printf("%-4s 经度 %6.2f°   r = %.3e m%n",
                names[i], Math.toDegrees(Math.atan2(y, x)), Math.hypot(x, y));
    }
}
cosmosWorldDestroy(world);
```

对照理论值：一天转过 `v·t/r`，水星 ≈ 4.1°、金星 ≈ 1.6°、地球 ≈ 1.0°、海王星 ≈ 0.006°。打印出来的经度就是仿真值，差多少就是这一天的数值误差——这正是下一步做对比实验的入口。

**把它变成实验**：把 `cosmosWorldCreate` 的第 4 个参数从 `2`（Yoshida4）换成 `0`（RapierForce，一阶半隐式）或 `4`（ForestRuth8），再跑一天比较经度误差；或者把第 5 个参数（`verlet_substeps`）从 1 调到 8，看误差怎么降。

### 示范二：地月系统 + Hill 球

要教的四件事：

1. **换中央天体**：`cosmosWorldSetCentralBody(world, 3)` 把地球放在原点；`cosmosWorldAddCelestial(world, 3, 4)` 打开地球的球谐 4 阶场（J2 项就来自这里）。
2. **多体引力源**：`cosmosWorldAddMoon(world, 0)` 把月球也登记成引力源，索引是内置卫星表里的位置（0 = 月球），越界返回 `-1` 而不是被夹到表尾。
3. **Hill 球**：`cosmosHillRadiusFor(world, body, a, e)` 算 `r_H = a(1-e)·(m/3M)^(1/3)`，告诉你"这颗卫星能稳住多远"。没设中央天体、或者给了不存在的天体句柄时返回 `NaN`；偏心率会被夹到 `0..=1`。
4. **同一天，量级差很远的两个轨道**：月球（3.844e8 m）一天走 13.2°，GEO 卫星（4.2164e7 m）一天走一圈多。

```java
final double GM_EARTH = 3.986004418e14;             // m³/s²

long world = cosmosWorldCreate(10.0, 8, 1, 2 /* Yoshida4 */, 1, 0.0);
cosmosWorldSetCentralBody(world, 3);                // 地球在原点
cosmosWorldAddCelestial(world, 3, 4);               // 地球场，球谐 4 阶
if (cosmosWorldAddMoon(world, 0) < 0)               // 月球登记为引力源
    throw new IllegalStateException("moon source: " + abiLastErrorCode());

long moon = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        7.342e22, 3.844e8, 0, 0, 0, 1022.0, 0, 1.7374e6));   // 384 400 km，1.022 km/s
long geo = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        1000.0, 4.2164e7, 0, 0, 0, 3074.7, 0, 10.0));        // 42 164 km，3.0747 km/s

for (int s = 0; s < 8640; s++) {                    // 一天
    if (cosmosWorldStep(world, 10.0) < 0) { System.out.println("skipped"); break; }
}

try (Arena arena = Arena.ofConfined()) {
    MemorySegment p = arena.allocate(24);
    cosmosBodyTranslationOut(world, moon, p.address());
    double mx = p.get(ValueLayout.JAVA_DOUBLE, 0);
    double my = p.get(ValueLayout.JAVA_DOUBLE, 8);
    System.out.printf("月球 r = %.4e m，相位 %6.2f°%n",
            Math.hypot(mx, my), Math.toDegrees(Math.atan2(my, mx)));

    // Hill 球：同样的公式，质量比不同，结果差五个数量级
    System.out.printf("月球   Hill = %.3e m%n", cosmosHillRadiusFor(world, moon, 3.844e8, 0.0549));
    System.out.printf("GEO    Hill = %.3e m%n", cosmosHillRadiusFor(world, geo, 4.2164e7, 0.0));
}
cosmosWorldDestroy(world);
```

对照理论值：月球相位一天 ≈ 13.2°（360°/27.3 d）；月球 Hill 球 ≈ 6.2e7 m（约轨道半径的六分之一，所以月球很稳）；而一颗 1 t 的 GEO 卫星 Hill 球只有 ~1.6 m——卫星靠的是测控，不是自身引力。地球绕太阳的 Hill 球则是熟知的 ≈1.5e9 m，和月球的差正好是质量比的立方根。

**把它变成实验**：把月球换成火星的 Phobos（a = 9.376e6 m、v = 2138 m/s、m = 1.06e16 kg）再算 Hill 球，看它为什么正在往火星上掉；或者把 `cosmosWorldAddMoon(world, 0)` 换成 `(world, 1)`（其他卫星）对比引力源索引。

### 示范三：双星系统（circumbinary 行星 + 弹弓效应）

要教的五件事：

1. **不需要新 API 就能跑多恒星**：把每颗恒星当普通动态天体插入，再对每颗调一次 `cosmosWorldAddNBody(world, body, mass)`，世界就会在**所有动态天体之间**做牛顿两两吸引。`cosmosWorldCreate` 的最后一个参数是软化长度的平方（这里 `(5e9)²`），避免近距离接触时出现奇点。
2. **双星轨道**：等质量 1 M☉、间距 `d = 0.2 AU`、圆轨道。两颗各绕共同质心 `d/2`，速度 `v = sqrt(G·M/(2d)) = 47.1 km/s`，周期 ≈ 23 天。
3. **P 型（circumbinary）行星**：放在 `1 AU`，也就是 5 倍双星间距之外（稳定区通常要 ≥ 2.5–3 倍），速度按"一颗 2 M☉ 恒星"算：`v = sqrt(2GM/r) = 42.1 km/s`。
4. **弹弓要瞄准恒星的将来位置**：恒星在动，直着瞄当前位置只会打空。圆轨道上 `θ = v·t/r`，瞄 `t` 之后的落点，再加一个**瞄准偏置**（impact parameter）——偏置就是弹弓的"擦过距离"。
5. **能量从哪来**：探测器 1000 kg，恒星 2e30 kg，差 27 个数量级，所以恒星几乎不变速，探测器却拿到了恒星轨道运动的一部分能量（实测 +27%）。

```java
final double G = 6.6743e-11, M_SUN = 1.98892e30, AU = 1.495978707e11;

double d = 0.2 * AU, r = d / 2.0;
double vStar = Math.sqrt(G * M_SUN / (2.0 * d));          // 47.1 km/s

long world = cosmosWorldCreate(10.0, 8, 1, 2 /* Yoshida4 */, 1, (5.0e9) * (5.0e9));
long starA = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        M_SUN, -r, 0, 0, 0, -vStar, 0, 7.0e8));
long starB = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        M_SUN,  r, 0, 0, 0,  vStar, 0, 7.0e8));
cosmosWorldAddNBody(world, starA, M_SUN);                  // 两两吸引，缺一颗就不是双星
cosmosWorldAddNBody(world, starB, M_SUN);

// P 型行星：1 AU，绕质心当"一颗 2 M☉ 恒星"
double rp = 1.0 * AU, vp = Math.sqrt(G * 2.0 * M_SUN / rp);
long planet = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        3.0e24, rp, 0, 0, 0, vp, 0, 7.0e7));

// 弹弓：瞄 starB 在 tEnc 之后的位置，再加 4e9 m 的瞄准偏置
double tEnc = 2.0e5;                                       // 约 2.3 天
double theta = vStar * tEnc / r;                           // 恒星转过的角度
double bx = r * Math.cos(theta), by = r * Math.sin(theta);
double sx = bx + 3.0e10, sy = by - 3.0e10;                 // 出发点
double ax = bx + 4.0e9,  ay = by + 4.0e9;                  // 瞄准点
long probe = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        1000.0, sx, sy, 0, (ax - sx) / tEnc, (ay - sy) / tEnc, 0, 10.0));

try (Arena arena = Arena.ofConfined()) {
    MemorySegment v = arena.allocate(24), p = arena.allocate(24);
    cosmosBodyLinvelOut(world, probe, v.address());
    double v0 = Math.hypot(v.get(ValueLayout.JAVA_DOUBLE, 0), v.get(ValueLayout.JAVA_DOUBLE, 8));

    for (int s = 0; s < 20000; s++) {                      // 2e5 s，一次 10 s
        if (cosmosWorldStep(world, 10.0) < 0) break;
    }

    cosmosBodyLinvelOut(world, probe, v.address());
    double v1 = Math.hypot(v.get(ValueLayout.JAVA_DOUBLE, 0), v.get(ValueLayout.JAVA_DOUBLE, 8));

    cosmosBodyTranslationOut(world, starA, p.address());
    double ax2 = p.get(ValueLayout.JAVA_DOUBLE, 0), ay2 = p.get(ValueLayout.JAVA_DOUBLE, 8);
    cosmosBodyTranslationOut(world, starB, p.address());
    double bx2 = p.get(ValueLayout.JAVA_DOUBLE, 0), by2 = p.get(ValueLayout.JAVA_DOUBLE, 8);

    System.out.printf("探测器 %.1f → %.1f km/s（%+.1f%%）%n",
            v0 / 1e3, v1 / 1e3, (v1 / v0 - 1.0) * 100.0);
    System.out.printf("双星间距 %.4f AU（初始 %.4f AU）%n",
            Math.hypot(bx2 - ax2, by2 - ay2) / AU, d / AU);
}
cosmosWorldDestroy(world);
```

实测（也是仓库里那条测试的断言）：探测器从 **214 km/s 提到 271 km/s（+27%）**，双星间距保持在 0.2 AU ± 0.8%，circumbinary 行星的轨道半径漂移 < 5%，四体总动量守恒到 `1e-6` 以内。

**把它变成实验**：把瞄准偏置从 `4e9` 分别改成 `1e9` / `1e10`，看偏置越小增益越大、但姿态越难；把 `cosmosWorldCreate` 的最后一个参数（软化）从 `(5e9)²` 降到 `(1e9)²`，看近距离掠过的精度变化；或者给探测器加一个初速反向的兄弟，验证"迎着恒星来会减速、跟着恒星走会加速"。

### 示范四：三体恒星系统（层级三体 + 弹弓）

要教的四件事：

1. **层级三体怎么摆**：内双星（0.2 AU）+ 外层第三颗星（5 AU）。外层不是"绕内双星转"，而是整个系统绕**总质心**转：`v_rel = sqrt(G·3M/d_out)`，AB 对分到 `d_out/3`（质量 2M 的那一边），C 分到 `2·d_out/3`。这样初始总动量为零，系统不会整体漂走。
2. **三颗都要登记**：`cosmosWorldAddNBody` 三发；少一颗，那颗就不参与两两吸引。
3. **弹弓第二次用**：外层星速度只有 ~15 km/s，`t` 之后几乎没动，瞄它的位置 + 偏置即可，射线一样的直线瞄准就够用。
4. **为什么层级能稳**：内外周期比远大于 1（这里约 90:1），所以内双星在外星潮汐下能被当成"一个 2 M☉ 点"——这正是 P 型行星能存在的理由。

```java
final double G = 6.6743e-11, M_SUN = 1.98892e30, AU = 1.495978707e11;

// 内双星：0.2 AU，1 M☉ + 1 M☉
double dIn = 0.2 * AU, rIn = dIn / 2.0;
double vIn = Math.sqrt(G * M_SUN / (2.0 * dIn));

// 外层：第三颗 1 M☉ 在 5 AU；整套系统绕总质心，初始总动量为零
double dOut = 5.0 * AU, mTot = 3.0 * M_SUN;
double vRel = Math.sqrt(G * mTot / dOut);
double vAB = vRel * (M_SUN / mTot);            // AB 对（2M）走慢一点
double vC  = vRel * (2.0 * M_SUN / mTot);
double ab0 = -dOut * (M_SUN / mTot);           // AB 质心的位置
double c0  =  dOut * (2.0 * M_SUN / mTot);     // C 的位置

long world = cosmosWorldCreate(10.0, 8, 1, 2 /* Yoshida4 */, 1, (5.0e9) * (5.0e9));
long starA = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        M_SUN, ab0 - rIn, 0, 0, 0, vAB - vIn, 0, 7.0e8));
long starB = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        M_SUN, ab0 + rIn, 0, 0, 0, vAB + vIn, 0, 7.0e8));
long starC = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        M_SUN, c0, 0, 0, 0, vC, 0, 7.0e8));
cosmosWorldAddNBody(world, starA, M_SUN);
cosmosWorldAddNBody(world, starB, M_SUN);
cosmosWorldAddNBody(world, starC, M_SUN);       // 少这一发，第三颗星就成了摆设

// 弹弓：外层星慢，瞄 1.6e5 s 后的位置 + 3.5e9 m 偏置
double tEnc = 1.6e5;
double cx = c0, cy = vC * tEnc;
double sx = cx + 3.0e10, sy = cy - 3.0e10;
double ax = cx + 3.5e9,  ay = cy + 3.5e9;
long probe = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        1000.0, sx, sy, 0, (ax - sx) / tEnc, (ay - sy) / tEnc, 0, 10.0));

for (int s = 0; s < 16000; s++) {
    if (cosmosWorldStep(world, 10.0) < 0) break;
}
cosmosWorldDestroy(world);
```

实测：内双星间距与 AB–C 距离都在 5% 内保持，探测器速度在一次掠过之后变化超过 3%。

**把它变成实验**：把外层从 5 AU 缩到 1.5 AU，看层级还稳不稳（内外周期比降到 ~10:1，内双星开始被撕）;让探测器先掠外层星、再掠内双星，做**连环弹弓**（经典"引力弹弓接力"）;或者把三颗星质量改成 2:1:0.5，看质心怎么偏。

### 示范五：小行星带（一颗描述，按需派生十万颗岩石）

要教的四件事：

1. **带不是天体列表，是"轨道族 + 种子"**：`CosmosBeltSpec` 只有 112 字节（半长轴区间、偏心率区间、倾角区间、真近点角区间、半径区间、名义数量、种子），`cosmosBeltParticle(spec, index, out)` 按索引确定性派生一颗。十万颗岩石只占一份描述，不占十万个刚体。
2. **同一个 index 永远是同一颗**：所以存档只要存这份描述，回放时 `index` 对得上；换 `seed` 就是另一条带。
3. **近场是采样，不是枚举**：`cosmosBeltParticlesNear(spec, frame, x, y, z, radius, budget, out, capacity, outWritten)` 的代价是 `budget`，不是人口；命中数超过 `capacity` 会返回 `COSMOS_SPEC_TRUNCATED` 并把 `written` 填满——不会静默丢。
4. **先用 `cosmosBeltValidate` 验一遍**：`e_max ≥ 1`、半长轴区间反了这类描述会在派生之前就被拒。

```java
// CosmosBeltSpec 是 112 字节的 repr(C)：parent@0, mu@8, a_min@16, a_max@24,
// e_min@32, e_max@40, inc_min@48, inc_max@56, phase_min@64, phase_max@72,
// radius_min@80, radius_max@88, count@96, seed@104
public static native int cosmosBeltValidate(long spec);
public static native int cosmosBeltParticle(long spec, long index, long outParticle);
public static native int cosmosBeltParticlesNear(long spec, int frame, double x, double y, double z,
        double radius, int budget, long outParticles, int capacity, long outWritten);

final double G = 6.6743e-11, M_SUN = 1.98892e30, AU = 1.495978707e11;

long world = cosmosWorldCreate(10.0, 8, 1, 2 /* Yoshida4 */, 1, 0.0);
int root = cosmosFrameAddRoot(world);                      // 带挂在哪个帧下

try (Arena arena = Arena.ofConfined()) {
    MemorySegment spec = arena.allocate(112, 8);           // CosmosBeltSpec
    spec.set(ValueLayout.JAVA_INT, 0, root);               // parent
    spec.set(ValueLayout.JAVA_DOUBLE, 8, G * M_SUN);       // mu：太阳
    spec.set(ValueLayout.JAVA_DOUBLE, 16, 2.2 * AU);       // a_min：主带内侧
    spec.set(ValueLayout.JAVA_DOUBLE, 24, 3.3 * AU);       // a_max
    spec.set(ValueLayout.JAVA_DOUBLE, 32, 0.0);            // e_min
    spec.set(ValueLayout.JAVA_DOUBLE, 40, 0.2);            // e_max
    spec.set(ValueLayout.JAVA_DOUBLE, 48, 0.0);            // inc_min
    spec.set(ValueLayout.JAVA_DOUBLE, 56, 0.2);            // inc_max
    spec.set(ValueLayout.JAVA_DOUBLE, 64, 0.0);            // phase_min
    spec.set(ValueLayout.JAVA_DOUBLE, 72, 2 * Math.PI);    // phase_max
    spec.set(ValueLayout.JAVA_DOUBLE, 80, 1.0e3);          // radius_min
    spec.set(ValueLayout.JAVA_DOUBLE, 88, 5.0e5);          // radius_max
    spec.set(ValueLayout.JAVA_LONG, 96, 100_000L);         // count：名义人口
    spec.set(ValueLayout.JAVA_LONG, 104, 42L);             // seed：换它换一条带

    if (cosmosBeltValidate(spec.address()) != 0)
        throw new IllegalStateException("belt spec rejected: " + abiLastErrorCode());

    // 派生第 7 颗：位置在带的父帧里，半径在声明区间内
    MemorySegment p = arena.allocate(40, 8);               // CosmosBeltParticle
    cosmosBeltParticle(spec.address(), 7, p.address());
    System.out.printf("第 7 颗：frame=%d  (%.3e, %.3e, %.3e) m, R=%.0f m%n",
            p.get(ValueLayout.JAVA_INT, 0),
            p.get(ValueLayout.JAVA_DOUBLE, 8),
            p.get(ValueLayout.JAVA_DOUBLE, 16),
            p.get(ValueLayout.JAVA_DOUBLE, 24),
            p.get(ValueLayout.JAVA_DOUBLE, 32));

    // 近场采样：给渲染用，代价是 budget 而不是人口
    MemorySegment hits = arena.allocate(40L * 64, 8);
    MemorySegment written = arena.allocate(4);
    int status = cosmosBeltParticlesNear(spec.address(), root,
            2.7 * AU, 0.0, 0.0, 10.0 * AU, 20_000,
            hits.address(), 64, written.address());
    System.out.printf("命中 %d 颗（status=%d%s）%n",
            written.get(ValueLayout.JAVA_INT, 0), status,
            status != 0 ? "，被 capacity 截断" : "");
}
cosmosWorldDestroy(world);
```

实测（仓库里的三条测试）：同一个 `index` 两次派生逐位相同、换 `seed` 就变；200 个样本全部落在 `[a_min(1-e_max), a_max(1+e_max)]` 环带内且半径在声明区间；`capacity = 16` + 大半径查询返回截断并把 16 个槽填满；`e_max = 1.5` 与倒置的半长轴区间都被 `cosmosBeltValidate` 拒绝。

**把它变成实验**：把 `seed` 从 42 换成 43，看同一批 `index` 整条带错位；把 `radius_max` 拉高到 `1e6`，观察"大石头"分布（这正是按尺寸筛选渲染的依据）；把 `count` 从十万改成一百万，验证派生成本不变（`count` 只影响采样的加权，不参与迭代）。

### 示范六：连环弹弓（一次穿越，两次助推）

要教的五件事：

1. **把系统做紧凑**：内双星 0.05 AU、外层星 0.3 AU。层级还算成立，但一次穿越只要几天——10 s 的步长上限才跑得动。
2. **连环不是"算两次瞄准"，而是一次瞄准 + 第一次偏折把轨道送进第二个靶区**：从外层星外侧沿 `−x` 直着打进来，但在 `y` 方向留 `8e9 m` 偏置；引力把它朝内侧掰，于是它自然指向内双星。
3. **实测**：外层星最近 `0.82e9 m`，掠过时速度 200 → **385 km/s**；随后进入内双星 `10e9 m` 以内，最终 **290 km/s（+45%）**。
4. **第二次可能加也可能减**：助推方向取决于内双星此刻的相位与掠过的几何。"连环"给的是两次相遇的机会，不是两次都送能量——把偏置改到 `12e9` / `14e9`，第二次就变成 `20e9 m` 开外，净效果掉到 `+2%` / `−13%`。
5. **判失败看 `r < 0`**：`cosmosWorldStep` 成功返回的是毫秒数。

```java
final double G = 6.6743e-11, M_SUN = 1.98892e30, AU = 1.495978707e11;

// 紧凑层级三体：内双星 0.05 AU，外层星 0.3 AU（摆法与示范四相同）
double dIn = 0.05 * AU, rIn = dIn / 2.0;
double vIn = Math.sqrt(G * M_SUN / (2.0 * dIn));
double dOut = 0.3 * AU, mTot = 3.0 * M_SUN;
double vRel = Math.sqrt(G * mTot / dOut);
double vAB = vRel * (M_SUN / mTot), vC = vRel * (2.0 * M_SUN / mTot);
double ab0 = -dOut * (M_SUN / mTot), c0 = dOut * (2.0 * M_SUN / mTot);

long world = cosmosWorldCreate(10.0, 8, 1, 2 /* Yoshida4 */, 1, (2.0e9) * (2.0e9));
long starA = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        M_SUN, ab0 - rIn, 0, 0, 0, vAB - vIn, 0, 7.0e8));
long starB = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        M_SUN, ab0 + rIn, 0, 0, 0, vAB + vIn, 0, 7.0e8));
long starC = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        M_SUN, c0, 0, 0, 0, vC, 0, 7.0e8));
cosmosWorldAddNBody(world, starA, M_SUN);
cosmosWorldAddNBody(world, starB, M_SUN);
cosmosWorldAddNBody(world, starC, M_SUN);

// 探测器：从外层星外侧 3e10 m 处沿 -x 打进来，y 方向留 8e9 m 偏置
long probe = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        1000.0, c0 + 3.0e10, 8.0e9, 0, -2.0e5, 0, 0, 10.0));

try (Arena arena = Arena.ofConfined()) {
    MemorySegment p = arena.allocate(24), v = arena.allocate(24);
    cosmosBodyLinvelOut(world, probe, v.address());
    double v0 = Math.hypot(v.get(ValueLayout.JAVA_DOUBLE, 0), v.get(ValueLayout.JAVA_DOUBLE, 8));

    double minC = Double.POSITIVE_INFINITY, minAB = Double.POSITIVE_INFINITY;
    for (int s = 0; s < 30000; s++) {                      // 3e5 s，一次 10 s
        if (cosmosWorldStep(world, 10.0) < 0) break;

        cosmosBodyTranslationOut(world, probe, p.address());
        double px = p.get(ValueLayout.JAVA_DOUBLE, 0), py = p.get(ValueLayout.JAVA_DOUBLE, 8);
        cosmosBodyTranslationOut(world, starC, p.address());
        minC = Math.min(minC, Math.hypot(px - p.get(ValueLayout.JAVA_DOUBLE, 0), py - p.get(ValueLayout.JAVA_DOUBLE, 8)));

        cosmosBodyTranslationOut(world, starA, p.address());
        double ax = p.get(ValueLayout.JAVA_DOUBLE, 0), ay = p.get(ValueLayout.JAVA_DOUBLE, 8);
        cosmosBodyTranslationOut(world, starB, p.address());
        double bx = p.get(ValueLayout.JAVA_DOUBLE, 0), by = p.get(ValueLayout.JAVA_DOUBLE, 8);
        minAB = Math.min(minAB, Math.hypot(px - (ax + bx) / 2.0, py - (ay + by) / 2.0));
    }

    cosmosBodyLinvelOut(world, probe, v.address());
    double v1 = Math.hypot(v.get(ValueLayout.JAVA_DOUBLE, 0), v.get(ValueLayout.JAVA_DOUBLE, 8));

    System.out.printf("掠过外层星 %.2e m；再进内双星 %.2e m%n", minC, minAB);
    System.out.printf("速度 %.1f → %.1f km/s（%+.0f%%）%n", v0 / 1e3, v1 / 1e3, (v1 / v0 - 1.0) * 100.0);
}
cosmosWorldDestroy(world);
```

测试里的断言就是上面三条：外层星掠近距离 < `2e9 m`、随后到内双星质心 < `1.5e10 m`、第一跳速度 > 1.5 倍初速、终速相对初速变化 > 20%。

**把它变成实验**：偏置 `8e9 → 12e9 / 14e9`，看第二次相遇距离怎么退到 `20e9+`、净增益怎么翻负；把内双星间距从 0.05 AU 改成 0.02 AU，看第二次助推变强还是变弱；或者把外层星换成 0.5 M☉，验证"轻的第一跳更少、但后续更容易被内双星捕获"。

### 示范七：N 颗恒星的预演（把"能不能成环"交给模拟）

要教的五件事：

1. **环速度必须用真实的环上合力**：`v = sqrt(G·m/(4R) · Σ_{k=1..N-1} csc(πk/N))`。用"包住质量"近似（`sqrt(G·N·M/2R)`）会得到错误初速——实测那样三元环抖得比五元环还厉害，那是速度给错了，不是物理。
2. **预演 = 跑若干个穿越时间 + 记录最大半径偏差**，穿越时间 `t_cross = sqrt(R³/(G·N·M))`。
3. **实测（R = 0.02 AU、6 个穿越时间）**：N=2 → 1.6%，N=3 → 2.6%，N=4 → 3.7%，N=5 → 4.9%——单调增长，二元最稳。
4. **N ≥ 4 的环在更长时间尺度上不稳定**（Maxwell 判据）：跑 8 个穿越时间偏差会继续翻倍，跑到几十个就会散开。这就是预演的价值：**别猜，跑一遍看偏差曲线**。
5. **同一组参数必须复现**：`seed` 不参与这里（没有随机），同一初值跑两次偏差逐位相同——所以它可以进回归测试。

```java
// 环速度：N 颗等质量恒星的正确圆周速度
static double ringSpeed(int n, double radius) {
    double sum = 0.0;
    for (int k = 1; k < n; k++) sum += 1.0 / Math.sin(Math.PI * k / n);
    return Math.sqrt(6.6743e-11 * 1.98892e30 * sum / (4.0 * radius));
}

// 跑 crossings 个穿越时间，返回最大半径偏差
static double preview(int n, double radius, double crossings) {
    final double M_SUN = 1.98892e30;
    long world = cosmosWorldCreate(10.0, 8, 1, 2 /* Yoshida4 */, 1, (5.0e8) * (5.0e8));
    double v = ringSpeed(n, radius);

    long[] stars = new long[n];
    for (int i = 0; i < n; i++) {
        double th = 2.0 * Math.PI * i / n;
        stars[i] = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
                M_SUN, radius * Math.cos(th), radius * Math.sin(th), 0,
                -v * Math.sin(th), v * Math.cos(th), 0, 7.0e8));
    }
    for (long s : stars) cosmosWorldAddNBody(world, s, M_SUN);

    double tCross = Math.sqrt(radius * radius * radius / (6.6743e-11 * n * M_SUN));
    int steps = (int) (crossings * tCross / 10.0);
    double worst = 0.0;

    try (Arena arena = Arena.ofConfined()) {
        MemorySegment p = arena.allocate(24);
        for (int s = 0; s < steps; s++) {
            if (cosmosWorldStep(world, 10.0) < 0) break;
            if (s % 50 != 0) continue;
            for (long star : stars) {
                cosmosBodyTranslationOut(world, star, p.address());
                double r = Math.hypot(p.get(ValueLayout.JAVA_DOUBLE, 0),
                                      p.get(ValueLayout.JAVA_DOUBLE, 8));
                worst = Math.max(worst, Math.abs(r - radius) / radius);
            }
        }
    }
    cosmosWorldDestroy(world);
    return worst;
}

// 预演三种配置
double radius = 0.02 * 1.495978707e11;
System.out.printf("N=2 %.1f%%   N=3 %.1f%%   N=5 %.1f%%%n",
        preview(2, radius, 6) * 100.0,
        preview(3, radius, 6) * 100.0,
        preview(5, radius, 6) * 100.0);
```

**把它变成实验**：把 N 一路加到 7、10，看偏差怎么抬；把 R 拉大一倍（穿越时间变长、软化相对变小）看同样的 N 会不会更稳；给每颗星 10% 的质量扰动，验证"对称一破，环立刻塌"（这时偏差曲线会指数抬头，而不是慢慢涨）。

### 示范八：后羿射日（十个太阳、九支箭、一颗行星重新演化）

这是把前面所有零件拼起来的一课，也是唯一一课"物理和神话有分歧"的示范。

**神话**：十日并出，焦禾稼，杀草木；后羿射落九日，留一日，天下安宁。
**物理**：行星的速度是按**十个太阳的总质量**匹配的。射掉九个之后，引力场瞬间只剩 1/10，而行星的速度没变——它不再被束缚，会**直接飞走**。所以"天下安宁"这件事，物理上必须有第二种作用把多余动能拿走（尘埃盘阻力、或者后羿再补一箭）。

要教的六件事：

1. **十日怎么摆**：一颗太阳在质心原点，另外九颗在 0.05 AU 的环上。环速度不能拍脑袋，要用"中心星的引力 + 环邻星的合力"：
   `v = sqrt(G·M/R + G·m/(4R) · Σ_{k=1..8} csc(πk/9)) ≈ 277 km/s`。
2. **行星相对推演**：行星放在 0.3 AU，按十颗太阳的总质量给圆速度 `v = sqrt(G·10M/r) = 172 km/s`，周期 `2πr/v ≈ 19 天`。
3. **"射日"在 ABI 上是一次世界重建**：`mps-cosmos` 没有"删除天体"和"设置速度"的入口（已发布的 C ABI 只做加法）。所以九支箭的写法是：**读出行星状态 → 销毁旧世界 → 用一颗太阳重建世界 → 把状态原样搬过去**。状态连续、世界不连续，恰好就是神话里的那个断点。
4. **射完之后行星立刻不服从**：同一位置、同一速度，逃逸速度只有 `sqrt(2GM/r) = 77 km/s`，而它带着 172 km/s——**超逃逸 2.24 倍**。跑 5e4 s，半径从 4.488e10 m 涨到 4.557e10 m。
5. **行星重新演化**：把速度按比例降到新圆轨道速度 `sqrt(GM/r) = 54 km/s`（相当于拿走 69% 的动能，这就是"尘埃盘/第二箭"），同一半径上重新跑：半径只漂 1%，周期 `2πr/v = 61 天`——正好是原来的 √10 倍（19 × √10 ≈ 60）。
6. **温度也一起算**：辐照 ∝ 太阳数 / r²。十日时 10 单位，一日时 1 单位，**同一半径上直接暗 10 倍**——这就是"天下安宁"的量化版。

```java
final double G = 6.6743e-11, M_SUN = 1.98892e30, AU = 1.495978707e11;
final int N_SUNS = 10;
final double RING_R = 0.05 * AU, PLANET_R = 0.3 * AU, PLANET_MASS = 5.972e24;

// 环上的正确圆速度：中心星 + 环邻星合力
static double ringSpeed(int ring, double radius) {
    double sum = 0.0;
    for (int k = 1; k < ring; k++) sum += 1.0 / Math.sin(Math.PI * k / ring);
    double central = 6.6743e-11 * 1.98892e30 / radius;
    double neighbours = 6.6743e-11 * 1.98892e30 / (4.0 * radius) * sum;
    return Math.sqrt(central + neighbours);
}

static long sun(long world, double mass, double px, double py, double pz,
                double vx, double vy, double vz) {
    long b = cosmosWorldInsertBody(world,
            cosmosSatelliteBuilder(mass, px, py, pz, vx, vy, vz, 7.0e8));
    cosmosWorldAddNBody(world, b, mass);           // 每颗太阳都要登记质量
    return b;
}

// ── 相一：十日 ──
long w1 = cosmosWorldCreate(10.0, 1 /* solver */, 0 /* ccd */, 2 /* Yoshida4 */, 1, (2.0e9) * (2.0e9));
sun(w1, M_SUN, 0, 0, 0, 0, 0, 0);                  // 中央太阳
double vRing = ringSpeed(N_SUNS - 1, RING_R);
for (int i = 0; i < N_SUNS - 1; i++) {
    double th = 2.0 * Math.PI * i / (N_SUNS - 1);
    sun(w1, M_SUN, RING_R * Math.cos(th), RING_R * Math.sin(th), 0,
            -vRing * Math.sin(th), vRing * Math.cos(th), 0);
}
double v10 = Math.sqrt(G * N_SUNS * M_SUN / PLANET_R);   // 172 km/s
long planet = cosmosWorldInsertBody(w1, cosmosSatelliteBuilder(
        PLANET_MASS, PLANET_R, 0, 0, 0, v10, 0, 7.0e7));

for (int s = 0; s < 5000; s++) cosmosWorldStep(w1, 10.0);   // 5e4 s
double[] state = readState(w1, planet);                     // {x,y,z,vx,vy,vz}
cosmosWorldDestroy(w1);

// ── 九支箭：状态搬进"只剩一个太阳"的新世界 ──
long w2 = cosmosWorldCreate(10.0, 1, 0, 2, 1, (2.0e9) * (2.0e9));
sun(w2, M_SUN, 0, 0, 0, 0, 0, 0);
long survivor = cosmosWorldInsertBody(w2, cosmosSatelliteBuilder(PLANET_MASS,
        state[0], state[1], state[2], state[3], state[4], state[5], 7.0e7));

double r0 = Math.hypot(state[0], state[1]);
double v0 = Math.hypot(state[3], state[4]);
System.out.printf("射日后：v = %.1f km/s，逃逸速度 = %.1f km/s（超 %.2f 倍）%n",
        v0 / 1e3, Math.sqrt(2 * G * M_SUN / r0) / 1e3, v0 / Math.sqrt(2 * G * M_SUN / r0));

for (int s = 0; s < 5000; s++) cosmosWorldStep(w2, 10.0);
double[] drifting = readState(w2, survivor);
System.out.printf("5e4 s 后半径 %.4e → %.4e m（在往外跑）%n",
        r0, Math.hypot(drifting[0], drifting[1]));
cosmosWorldDestroy(w2);

// ── 相三：耗散（尘埃盘 / 第二箭）把多余动能拿走，行星重新成轨 ──
long w3 = cosmosWorldCreate(10.0, 1, 0, 2, 1, (2.0e9) * (2.0e9));
sun(w3, M_SUN, 0, 0, 0, 0, 0, 0);
double r3 = Math.hypot(drifting[0], drifting[1]);
double vCirc = Math.sqrt(G * M_SUN / r3);
double k = vCirc / Math.hypot(drifting[3], drifting[4]);   // ≈ 0.314
long settled = cosmosWorldInsertBody(w3, cosmosSatelliteBuilder(PLANET_MASS,
        drifting[0], drifting[1], drifting[2],
        drifting[3] * k, drifting[4] * k, drifting[5] * k, 7.0e7));

for (int s = 0; s < 5000; s++) cosmosWorldStep(w3, 10.0);
double[] after = readState(w3, settled);
System.out.printf("相三：半径 %.4e → %.4e m，周期 %.1f 天（开普勒 0.3 AU ≈ 61 天）%n",
        r3, Math.hypot(after[0], after[1]), 2 * Math.PI * r3 / vCirc / 86400.0);
cosmosWorldDestroy(w3);
```

`readState(world, body)` 就是 `cosmosBodyTranslationOut` + `cosmosBodyLinvelOut` 各读一次、拼成 6 个 `double`——两个示范都用同一个写法。

仓库里的测试把上面三段的数字都钉住了：相一半径漂 0.14%、相二速度是逃逸速度的 2.24 倍且半径在涨、相三半径漂 1% 内且周期落在 0.3 AU 的开普勒值上。

#### 延伸一：N 个太阳的 √N 定律（同一半径，只改太阳数）

把太阳数当参数，行星放同一个半径 `0.5 AU`，圆速度必须按 `v = sqrt(G·N·M/r)` 走，周期按 `1/√N` 走。仓库里的测试对 N = 1 / 3 / 10 各跑一段，速度与公式符合到 2%、半径漂移 < 5%，周期比值也落在解析值上：

| 太阳数 N | 0.5 AU 处需要的圆速度 | 周期 |
| --- | --- | --- |
| 1 | 42.1 km/s | 129 天 |
| 3 | 73.0 km/s | 74.5 天 |
| 10 | 133.2 km/s | 40.8 天 |

也就是说：**多一个太阳不是"快一点"，而是"快 √N 倍、周期短 1/√N"**。这也是为什么十日当空时那颗行星只要 19 天就绕一圈（对比一日时的 61 天，比值正是 √10）。

#### 延伸二：只射掉一部分太阳，行星会留在一条椭圆上

射日之后行星还束不束缚，只取决于一个比值：**它的速度 ÷ 剩下 k 个太阳在该半径处的逃逸速度 = √(5/k)**（因为原速度对应 10 个太阳的圆轨道，而逃逸速度对应 2k 个太阳）。

| 留下的太阳数 k | v / v_esc = √(5/k) | 结果 |
| --- | --- | --- |
| 10（一箭未发） | 0.71 | 圆轨道：0.3 AU，19 天 |
| 6（射掉 4） | 0.91 | **束缚椭圆**：a ≈ 0.90 AU、e ≈ 0.67，近日点 0.3 AU、远日点 1.5 AU、周期 ≈ 127 天 |
| 5（射掉 5） | 1.00 | **恰好抛物线**——临界，多射一个就留不住 |
| 1（射掉 9） | 2.24 | 双曲逃逸（示范八主线的那个情形） |

测试里对 k = 6 的那条椭圆做了三项断言：比动能 < 0（束缚）、半长轴由 vis-viva 解出且 `a > r`、偏心率落在 `0.5..0.85`，并且再跑一段确认半径在往远日点涨。所以"后羿该射几个"在物理上是有答案的：**射到 5 个是临界，射到 6 个以上行星才有家**。

**把它变成实验**：把 `N_SUNS` 从 10 改成 100，看行星需要的速度是不是真按 √100 = 10 倍走；或者只射掉 4 个太阳，然后让行星跑满 127 天，验证它回到近日点时半径正好是 0.3 AU（这条完整椭圆跑满要约 1.1e7 s，10 s 步长下是一百万步，用 `--release` 更好受）。

## 实战测试：三级火箭入轨（Java）

这是唯一一个**实战测试**而不是教学示范：一枚土星五号量级的三级火箭从赤道起飞，按固定俯仰程序
飞，两次分离，865 s 后必须稳稳待在 200 km 轨道上。全过程由真引擎积分 —— 地球带谐项、指数大气、
共享内存命令环都是 `mps-cosmos` 自己算的 —— 下面每个数字都由
`crates/mps-test/src/cosmos/rocket.rs` 每次运行断言，JNI 面由
`crates/mps-test/src/jni/jni_rocket.rs` 镜像验证。

### 车体（真实量级，土星五号级）

| 级 | 干重 | 推进剂 | 推力 | 比冲 | 质量流率 | 满燃烧 | 理想 Δv |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1（S-IC 类） | 130 000 kg | 2 150 000 kg | 34.5 MN | 263 s | 13 376.505 kg/s | 160.730 s | 3 281.195 m/s |
| 2（S-II 类） | 40 000 kg | 450 000 kg | 5.0 MN | 421 s | 1 211.064 kg/s | 371.574 s | 4 177.955 m/s |
| 3（S-IVB 类） | 12 000 kg | 105 000 kg | 1.0 MN | 421 s | 242.213 kg/s | 433.503 s | 2 730.650 m/s |
| 载荷 | 100 000 kg | — | — | — | — | — | — |

起飞质量 **2 987 000 kg**，一级推重比 **1.1778**，总理想 Δv **10 189.800 m/s**。每次点火时的
堆叠质量 = 该级本身 + 它上面的一切，三级齐奥尔科夫斯基项就是这样加起来的。

### 三条 ABI 事实决定了这个模型的形状

1. **质量只能建体时设定。** `rigid_body_builder_set_additional_mass` 是唯一写入点，所以刚体在
   燃烧中不可能"变轻"。取巧的办法不是假装：级内保持点火质量 `m0`，把**推力按 `m0/m(t)` 缩放**，
   于是刚体真正感受到的加速度是 `T/m(t)` —— 正好是变质量解。唯一没被修正的是阻力（引擎按常数
   `m0` 除），一级关机时最多低估 3.6 倍（`837/2987 = 0.28`），折合账本上约 **48 m/s** 的不确定性，
   落在容差内，但写明而不藏。
2. **没有"删除天体"入口**，所以一次分离 = *读状态、销毁世界、建下一级的世界、把状态搬过去* ——
   和后羿那一课射掉太阳是同一招。三级就是三个世界，第三个留着滑行。
3. **也没有"加力"的 C 入口。** 推力走共享内存 arena（`CommandType 0 = AddForce`），每步一条命令，
   于是主循环看起来就是 arena 那个例子：写力、提交、步进、读回。

### 程序

```java
// 原生声明在 MPSNative 里；这里只写程序本体。
static final int    EARTH = 3;                       // 0 = 太阳 .. 9 = 海王星
static final double MU = 3.9860044147e14;            // m^3/s^2
static final double RE = 6_378_136.3e0;              // m —— 也是引擎的高度基准
static final double G0 = 9.80665, DT = 0.5;

// 每级：干重、推进剂、推力、比冲（一级在最前）
static final double[][] ST = {
    {130_000, 2_150_000, 34_500_000, 263},
    { 40_000,   450_000,  5_000_000, 421},
    { 12_000,   105_000,  1_000_000, 421},
};
static final double PAYLOAD = 100_000;

// （起飞后秒数，相对当地水平面的仰角[度]）—— 常数表，不是靠调参凑的反馈环；
// 为什么"保持一个角度"飞不进去，见下面第 4 条。
static final double[][] PITCH = {{10, 90}, {153, 31.6}, {599, 19.6}, {1134, 3.5}};

static double stackedMass(int stage) {               // 该级点火时的堆叠质量
    double m = PAYLOAD;
    for (int i = stage; i < ST.length; i++) m += ST[i][0] + ST[i][1];
    return m;
}

static double elevation(double t) {
    for (int i = PITCH.length - 1; i >= 0; i--)
        if (t >= PITCH[i][0]) return Math.toRadians(PITCH[i][1]);
    return Math.toRadians(PITCH[0][1]);
}

/** 一级 = 一个新世界：地球（带 J2 与大气）+ 本体的体 + 一个 arena 用来推。 */
static long launch(int stage, double[] state, double[] dv) { ... }

// 燃烧中的每一步：
double m        = m0 - mdot * t;                     // 此刻"本该"的质量
double thrust   = ST[stage][2] * m0 / m;              // 于是 a = F/m0 = T/m（事实 1）
double el       = elevation(t);
double fx = thrust * Math.cos(el) * east.x, ... ;     // 沿航迹 + 当地竖直两个分量
writeCommand(arena, 0 /*AddForce*/, 0 /*arena 体索引*/, fx, fy, fz);
commit(arena);
int r = cosmosWorldStep(world, DT);                   // 排空 -> 积分 -> 回写
```

完整程序（建世界、arena 头偏移 44/56/96/124、姿态 seqlock、两次分离、三级闭环关机）在
`crates/mps-test/src/cosmos/rocket.rs`；Java 侧是同一串调用，
`crates/mps-test/src/jni/jni_rocket.rs` 证明 JNI 面这条通路确实通。

### 跑一次的结果

| 阶段 | 燃烧 | delivered Δv | 重力损失 | 阻力损失 | 关机高度 |
| --- | --- | --- | --- | --- | --- |
| 一级 | 160.730 s（322 步） | 3 281.189 m/s | 496.198 m/s | 15.159 m/s | 59.957 km |
| 二级 | 371.574 s（744 步） | 4 177.955 m/s | 409.491 m/s | 0.166 m/s | 189.280 km |
| 三级 | 332.000 s / 可用 433.503 s（664 步） | 1 911.326 m/s | 0.205 m/s | 0.0002 m/s | 187.953 km |

关机时刻 **t = 864.304 s**：高度 **187.953 km**、速度 **7 795.516 m/s**，当地圆速度 7 791.400 m/s
（**+0.053 %**）。密切轨道 **186.425 × 203.372 km**，`e = 0.001289`，`a = 6 573.035 km`，
并且真的能飞完一整圈：5 303.467 s、10 607 步，比角动量相对漂移 `4.397e-7`，
比能量 `-3.0320915e7 J/kg`（为负 —— 束缚）。

Δv 账本才是这个测试的重点：

```text
ideal     10 189.800 m/s   （3 281.195 + 4 177.955 + 2 730.650，逐级齐奥尔科夫斯基）
delivered  9 370.470 m/s   （3 281.189 + 4 177.955 + 1 911.326，燃烧中 ∫T/m(t) dt）
required   8 251.634 m/s   （7 330.415 速度项 + 905.894 重力 + 15.325 阻力）
```

断言的是 `ideal >= delivered >= required`，以及那个残差：**1 118.836 m/s 的转向缺口**就是这张俯仰表
的代价 —— 说"真实火箭的余量花在转向而不是花在凑数字上"，这才是诚实的说法。

### 太空天气是一个开关，而且默认关着

大气默认是静态的：静日和太阳活动峰年的密度一样。`cosmosWorldSetSpaceWeather(world, f107, f107Ref, alpha)`
打开 F10.7 代理模型（`密度 *= exp(alpha × (f10.7 − f10.7Ref))`；只要纯函数的宿主可以直接用
`space_solar_activity_density_correction`）。取 `alpha = 0.018 /sfu` 时，70 → 200 sfu 会把密度乘上
**10.38** —— 也就是 400 km 卫星的衰减会差一个量级，而同一个开关对 50 km 的阻力加速度用同样的倍数。
两条诚实的限度：单一 `alpha` 与高度无关（真实热层在 400 km 的响应远大于 120 km）；并且这个设置是
场景参数、不进存档 —— `cosmosWorldSpaceWeatherOut` 读回，`restore` 会清掉，存盘的世界回来时它是关的。
默认路径与上一版逐位相同：开关不动时，上面那组发射数字不会变。

### 这一课教六件事

1. **分离就是重建世界**，因为已发布 ABI 只做加法、没有删除入口。接缝处状态连续，世界不连续。
2. **常质量刚体 + 按比例缩放推力可以精确复现变质量 Δv** —— delivered 3 281.189 对 ideal
   3 281.195，相对误差 `2e-6` —— 但更要清楚这个把戏**没有**修正哪一项（阻力），而不是假装整个模型精确。
3. **力要在步中点采样。** 引擎把一条 `AddForce` 当成整步常量，步首采样会丢掉约 **0.45 %**
   的 delivered Δv（这是左端点求积偏差，不是物理错误）。改步中点后前两级进到 `2e-6` 以内。
4. **单一俯仰角飞不了这辆车。** 二三级保持"离竖直 85–90°"，二级点火推重比只有 0.72、竖直分量几乎为零，
   抵不过 8.4 m/s² 重力场，一次燃烧之内就会再入。上面那张四点表是能让轨道闭合的最小程序，
   而且邻域用网格验证过，测试不是卡在关机悬崖边上。
5. **闭环关机不等于燃料耗尽关机。** 三级在密切远地点达到 200 km 时关机，于是还剩
   **24 585 kg / 105 000 kg（23.41 %）** 没用完。断言"每级都烧干"对真实发射剖面是假命题；
   测试断言的是真的部分（一二级烧干到 `1e-9`，三级是制导关机）。
6. **单一指数根本不是大气。** 现在用的是 US Standard Atmosphere 1976 —— 86 km 以下七层解析气压公式，
   86–1000 km 用标准自己发布的表值做对数插值 —— 有意思的是旧曲线**两个方向都错**：约 15 km 以下单一
   `H = 8.5 km` 指数反而**更薄**（11 km 低 8 %），再往上则厚得多（20 km 是 1.31 倍、32 km 2.09 倍、
   50 km 3.33 倍、71 km 4.01 倍、100 km 17.0 倍），到了轨道上又塌成 0（200 km 薄 3.4 倍、400 km 差九个
   数量级）。所以起飞段的阻力账只挪了 16%（18.3 → 15.3 m/s）—— 低空偏薄与高空偏厚在积分里部分抵消 ——
   真正的变化落在**轨道**上：200 km 从 `7.40e-11` 变成 `2.54e-10 kg/m³`、400 km 从 `4.47e-21` 变成
   `4.63e-12`，这就是 `enable_drag` 在 LEO 从"死代码"变成"真力"的差别。另外引擎里原本有**两条**扰动路径
   （`OrbitIntegration::RapierForce` 的力注入，以及显式/Verlet/Yoshida 积分器），这次两条都必须换，
   现在有守卫测试在它们不再共用同一个密度入口时直接失败。还有一个容易踩的细节：八个解析层基点用的是
   **位势高度**，拿它们直接和"同一几何高度"公布的密度比会看到 0.2–12 % 的差 —— 那是单位约定差，不是模型错。

### 把它变成实验

加第四级，看看同样的 10.19 km/s 理想 Δv 能换来多少载荷；或者把目标远地点抬到 400 km，看三级剩余推进剂
一路缩到零；或者把 `enable_drag = 0`，确认账本正好少掉那 15.3 m/s 的阻力项而轨道几乎不动 ——
然后把目标轨道抬到 300 km，再看这句话什么时候不再成立。

## 实战项目：尘埃云光谱台

把前面几块拼成一个能跑的东西：一个 JVM 程序（`DustLab.java`）在**每步十万条力**的负载下推进 SPH 尘云 600 步，**开 GPU 管线**，并且每 20 帧对一条视线算一次散射光谱。三块能力全部走 JNI —— 粒子管线与 tyndall 光谱面就是这一轮补上的 JNI 镜像（`fluid*` / `particlePipeline*` / `tyndall*`，48 个入口，守卫测试在 `crates/mps-test/src/jni/jni_pipeline_surface.rs`）。

```text
dust_lab/
  src/org/polaris2023/mps/MPSNative.java    native 声明（类名必须正好是这个）
  src/org/polaris2023/mps/DustLab.java      主程序
```

```powershell
cargo build --release -p mps-jni                        # 宿主永远是纯 CPU 库
cargo build --release -p mps-gpu -p mps-wgpu -p mps-cuda -p mps-cann -p mps-opencl  # 各后端 dll，和它放到同一个目录
javac -d out src/org/polaris2023/mps/*.java
java -cp out org.polaris2023.mps.DustLab "$PWD/target/release/libmps.so"
```

### 1. 场景：一个世界 + 一池 SPH + 四个力场

```java
long world = worldCreate(0, -9.81, 0);

int fluid = (int) fluidCreate(world, 0, -9.81, 0,
        0.25,            // 光滑半径 h
        2000.0,          // 状态方程刚度 k
        1000.0,          // 静止密度
        0.01,            // 粘度
        0.02);           // 表面张力
if (fluid < 0) throw new IllegalStateException("fluidCreate: " + abiLastErrorCode());

// 10 万粒子：80 × 80 × 16 的方块，一颗粒子 1 g（一次性建场，不是每帧）
for (int i = 0; i < 80; i++)
    for (int j = 0; j < 80; j++)
        for (int k = 0; k < 16; k++)
            fluidAddParticle(world, fluid,
                    i * 0.1, 5.0 + k * 0.1, j * 0.1,
                    0, 0, 0, 1.0e-3);

// 力场：一次调用，整池粒子都吃，不需要逐粒子循环
fluidForceFieldAddUniform(world, fluid, 0, -9.81, 0, 1);
fluidForceFieldAddWind(world, fluid, 6, 0, 0, 0.5, 1);
fluidForceFieldAddPointGravity(world, fluid, 4, 5, 4, 2.0, 0.5, 1);
fluidForceFieldAddVortex(world, fluid, 4, 5, 4, 0, 1, 0, 1.5, 1);
```

四个 `fluidForceFieldAdd*` 返回 `long` 的场 id（失败是 `-1`），后续用 `fluidForceFieldSetMask` / `fluidForceFieldRemove` / `fluidForceFieldCount` 管理；`persistent = 0` 的瞬时场只活一步。

### 2. 巨量力：力队列（Java 侧共享内存）

力队列是"超级多"的正解：Java 做唯一生产者，把 N 条力写进一块共享内存，Rust 一次调用全部消化。

```java
private static final int  QUEUE_CAP    = 1 << 16;   // 必须是 2 的幂，上限 1 << 20
private static final int  QUEUE_STRIDE = 7;         // body_id + force(3) + torque(3)
private static final long Q_HEADER  = 64;           // capacity@0 head@8 tail@16 gen@24 stride@32 flags@36
private static final long Q_BITMAP  = ((QUEUE_CAP + 63) / 64) * 8;
private static final long Q_PAYLOAD = Q_HEADER + Q_BITMAP;
private static final VarHandle LONG = ValueLayout.JAVA_LONG.varHandle();

MemorySegment queue = arena.allocate(Q_PAYLOAD + (long) QUEUE_CAP * QUEUE_STRIDE * 8, 64);
queue.set(ValueLayout.JAVA_LONG, 0, QUEUE_CAP);      // capacity：2 的幂，Rust 用它算掩码
queue.set(ValueLayout.JAVA_INT, 32, QUEUE_STRIDE);   // stride：6 或 7
```

每帧填满并发布：

```java
long head = (long) LONG.getAcquire(queue, 8L);
for (int s = 0; s < QUEUE_CAP; s++) {
    int  idx  = (int) ((head + s) & (QUEUE_CAP - 1));
    long slot = Q_PAYLOAD + (long) idx * QUEUE_STRIDE * 8;

    // 槽是一段 f64：handle 也按数值写（Rust 侧是 slot[0] as u64），不能按位写
    queue.set(ValueLayout.JAVA_DOUBLE, slot,      (double) handles[s]);
    queue.set(ValueLayout.JAVA_DOUBLE, slot + 8,  fx);
    queue.set(ValueLayout.JAVA_DOUBLE, slot + 16, fy);
    queue.set(ValueLayout.JAVA_DOUBLE, slot + 24, fz);
    queue.set(ValueLayout.JAVA_DOUBLE, slot + 32, tx);   // stride = 6 时省略力矩
    queue.set(ValueLayout.JAVA_DOUBLE, slot + 40, ty);
    queue.set(ValueLayout.JAVA_DOUBLE, slot + 48, tz);

    long word = Q_HEADER + ((long) idx >>> 6) * 8;       // 位图：1 bit 一个槽
    LONG.setRelease(queue, word, (long) LONG.get(queue, word) | (1L << (idx & 63)));
}
LONG.setRelease(queue, 8L, head + QUEUE_CAP);            // 发布 head

rigidBodyConsumeForceQueue(world, queue.address());       // 消费并清位，必须在 worldStep 之前
worldStep(world, 1.0 / 60.0);
```

队列的硬约束：`capacity` 必须是 2 的幂且 `≤ 1 << 20`；`stride` 只能是 6 或 7；负载里出现任何 `NaN/Inf`（连 body_id 一起查）会让**整次调用**失败并报 `ERR_INVALID_ARGUMENT`；`flags` 的 bit 0 是暂停开关；生产者在 Rust 消费期间不能让 `head - tail > capacity`。

### 3. 打开 GPU

```java
fluidSetStackMode(world, fluid, 1);                       // per-cell：GPU 友好的栈布局
fluidSetStepOptions(world, fluid, 1, 1, 1, 0);            // SIMD / 并行 / 不跳过非有限扫描
fluidSetPipelineLimits(world, fluid,
        200_000 /* 粒子上限 */, 256 /* 每轴 cell 上限 */, 1 << 20 /* cell 上限 */, 1 << 22 /* pair 上限 */);

fluidSetGpuMode(world, fluid, 0);                         // 0 = AUTO：下一步探测设备
fluidSetGpuThreshold(world, fluid, 4096);                 // 少于 4096 粒子仍然走 CPU（默认 512）
fluidSetGpuAdapterPolicy(world, fluid, 0, 1, 1);          // 不允许软件适配器 / 拒绝虚拟 GPU / 允许 f32 设备跑 f64 数据

fluidStep(world, fluid, 1.0 / 60.0);

// 真上 GPU 了吗？别猜，读报告（FluidBackendReport 16 字节）
MemorySegment backend = arena.allocate(16);
if (fluidGetBackend(world, fluid, backend.address())) {
    int     code      = backend.get(ValueLayout.JAVA_INT, 0);
    boolean onGpu     = backend.get(ValueLayout.JAVA_BYTE, 4) != 0;
    int     reason    = backend.get(ValueLayout.JAVA_INT, 8);
    boolean hasDevice = backend.get(ValueLayout.JAVA_BYTE, 12) != 0;
    System.out.printf("backend=%d gpu=%b reason=%d device=%b%n", code, onGpu, reason, hasDevice);
}
```

`reason` 就是"为什么没用上 GPU"，别把它当错误吞掉：

| 码 | 含义 |
| --- | --- |
| 0 | 未报告回退原因。首次步进前 CPU 也返回 0，须在步进后读取 `gpu` 字段确认是否使用了 GPU |
| 1 | 被显式关掉（`fluidDisableGpu` / `worldDisableFluidGpu` / `particlePipelineDisableGpuGlobally`） |
| 2 | 保留位：编译期没编进 GPU（现在不再产生） |
| 3 | 没有可用适配器 |
| 4 | 保留位：平台不支持（现在不再产生） |
| 5 | 精度不匹配（f64 数据 + 只支持 f32 的设备） |
| 6 | 初始化失败 |
| 7 | 设备丢失 |
| 8 | 粒子数低于阈值 |
| 9 | 超出每步预算（`max_pairs` / `max_particles`） |
| 10 | **没加载到 GPU 库**（找不到、加载失败、或 ABI 版本不符） |
| 11 | 库加载了，但这个后端在这台机器上跑不起来（没驱动、没 CUDA 运行时） |

GPU 现在是**可加载的库**，不是编译期开关：`mps` 自己一个图形栈都不链。`mps-gpu` 负责调度，按需打开四个后端之一：`mps-cann`（华为 Ascend NPU，走 CANN/AscendCL）、`mps-cuda`（NVIDIA）、`mps-wgpu`（wgpu 走 Vulkan / DX12 / Metal / GL）、`mps-opencl`（Kirin / Maleoon 等 OpenCL 1.2+ 设备），顺序就是列出的顺序，库放在引擎同目录或由 `MPS_GPU_LIB` 指定；`MPS_GPU_BACKEND` 可以改顺序或限定，而一旦显式指定就不会回退到别的后端。放上库，这一步就能用设备；不放，每一步都留在 CPU 上并报 `reason = 10` —— 同一个二进制，不用重编。库放在别处的 JVM 用 `gpuRegisterLibrary(path)`（或 `gpuRegisterLibraryBytes(bytes, name)`）注册，`gpuCopyBackendName` 告诉你生效的是哪个。上面那张表就是这个设计的要点：既然"没编进去"不再是答案，缺库就必须自己说出来。

**latch 是单向的**：`fluidDisableGpu`（单池）、`worldDisableFluidGpu`（整世界）、`particlePipelineDisableGpuGlobally`（进程级）、以及环境变量 `RAPIER_GPU=off` 任一触发后，再调 `fluidSetGpuMode(world, fluid, 0)` 会被 `ERR_UNSUPPORTED` 拒绝。软体管线是同一套语义：`softPipelineSetGpuMode` / `softPipelineSetGpuThreshold`，环境变量 `RAPIER_SOFT_GPU`。

CI 的 Linux runner 没有 adapter，所以 `--all-features` 只覆盖"无设备"分支：那边拿到 `reason = 3`（测试二进制旁边没放 GPU 库时是 `10`）是**正常结论**，不是回归。

### 4. 主循环：力 + 步进 + 光谱

```java
MemorySegment rgb = arena.allocate(24);                   // 三个 f64：r / g / b

for (int f = 0; f < 600; f++) {
    pushForceBatch(queue, handles);                       // 第 2 步那段写入 + 发布
    rigidBodyConsumeForceQueue(world, queue.address());
    worldStep(world, 1.0 / 60.0);                         // 刚体
    fluidStep(world, fluid, 1.0 / 60.0);                   // 粒子云（力场在这里生效）

    if (f % 20 != 0) continue;

    boolean ok = tyndallSpectralFullFromWorld(world,
            0 /* TYNDALL_SOURCE_FLUID */, fluid,          // 从世界的粒子云里直接取粒子
            0, 8, -6,                                     // 视线起点
            0, -0.35, 1,                                  // 视线方向
            12.0,                                         // 视线长度
            0.25,                                         // 光滑半径，和 SPH 的 h 一致
            0.9, 2.2, 5.4,                                // σ_sca r/g/b —— 蓝端散射更强 = 烟偏蓝
            1.0, 2.5, 6.0,                                // σ_ext r/g/b
            0.6,                                          // Henyey-Greenstein 各向异性 g
            1.0, 1.0, 1.0,                                // 光源 rgb
            32,                                           // 每段采样步数
            3,                                            // 多重散射阶数，1 = 单次散射
            0.5,                                          // geometric_factor
            rgb.address(), rgb.address() + 8, rgb.address() + 16);

    if (ok) {
        System.out.printf("frame %3d  rgb %.4f %.4f %.4f%n", f,
                rgb.get(ValueLayout.JAVA_DOUBLE, 0),
                rgb.get(ValueLayout.JAVA_DOUBLE, 8),
                rgb.get(ValueLayout.JAVA_DOUBLE, 16));
    }
}
```

顺序很关键：**先 `fluidStep` 再算散射**，否则读到的是上一帧的粒子。`tyndallSourceAbiVersion()` 当前是 2，换版本时先读它再决定参数；只要单次散射可以用 `tyndallSpectralFromWorld`，标量亮度用 `tyndallInscatterFromWorld`（加速版 `tyndallInscatterFromWorldAccelerated` 结果逐位一致）。

### 5. 真正的光谱曲线（Rust 侧）

JNI 侧的 tyndall 入口给的是三通道 + 多重散射亮度；要"波长 → 散射系数"的谱曲线，用公式层：

```rust
use mps_formula::tyndall_spectral::{mie_spectral_samples, spectral_samples_to_rgb};

// 120 nm 尘粒、折射率 1.33 + 0.001i，在 380~780 nm 上取 81 个点
let samples = mie_spectral_samples(120e-9, 1.33, 0.001, 81).expect("Mie 参数合法");
// samples: Vec<(λ_nm, σ_sca, σ_ext)>，升序

let spectrum: Vec<(f64, f64)> = samples.iter().map(|&(l, s, _)| (l, s)).collect();
print_spectrum(&spectrum);                        // 你自己的画图/落盘

if let Some(rgb) = spectral_samples_to_rgb(&spectrum) {
    // 按 ȳ 积分归一化过的线性 sRGB：一条平谱 = 单位亮度
    println!("色度 ≈ ({:.3}, {:.3}, {:.3})", rgb.r, rgb.g, rgb.b);
}
```

这条谱曲线的物理含义正好解释了第 4 步为什么把 `σ_sca` 的蓝端调大：`σ ∝ λ^-n`，短波散射更强，厚介质就偏蓝、逆光就偏红。想要"更厚更红"的多重散射效果，把 `orders` 从 3 提到 5~8，代价是线性增长。

### 6. 这个项目的四个坑

- **力只活一步**：`rigidBodyConsumeForceQueue` 必须在 `worldStep` 之前；反之写入的力下一帧就没了。
- **队列是共享内存，不是消息队列**：容量 2 的幂、`stride` 只能是 6/7、槽是 f64 所以 handle 要按数值写、非有限值整批失败、`head - tail` 不能超过容量。
- **GPU 开关不是"打开"，是"允许"**：`AUTO` 只是允许探测，最终要看 `reason`；latch 一旦闭合只能重启进程。
- **光谱读的是世界里的粒子**：`TYNDALL_SOURCE_FLUID` + 流体 id，先步进后算；空云会明确报错而不是返回 0 亮度。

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
