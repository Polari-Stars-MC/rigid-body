# mps-jni — JVM 侧 cdylib

**索引** [agent-map-zh.md](../../agent-map-zh.md) · **English** [mps-jni.md](../../agent-map/host/mps-jni.md) · **相邻** [mps-ffm](mps-ffm.md)、[mps-core](../core/mps-core.md)、[mps-cosmos](../cosmos/mps-cosmos.md)

**负责** JVM 加载的那个库（`[lib] name = "mps"`，即 `libmps` / `mps.dll`）：940 个入口、149 个文件、不含物理逻辑。它链接 `mps-core`、`mps-cosmos`、`mps-ffm`、`mps-formula`，把 `long` 句柄翻译成 Rust 值再翻回去。

**入口** [lib.rs](../../../crates/mps-jni/src/lib.rs)。入口用三个宏写（[macros.rs](../../../crates/mps-jni/src/macros.rs)）：`jni!`、`jni_e_c!`、`jni_space!`。

## 文件在哪

| 主题 | 路径 |
| --- | --- |
| 面向 JVM 的两棵树 | [rapier/](../../../crates/mps-jni/src/rapier)、[cosmos/](../../../crates/mps-jni/src/cosmos) |
| 访问模式探测（`modesEnabled`、可用性） | [modes.rs](../../../crates/mps-jni/src/modes.rs) |
| 参数转换、句柄解析 | [helper.rs](../../../crates/mps-jni/src/helper.rs)、[prelude.rs](../../../crates/mps-jni/src/prelude.rs) |
| ABI 回读与诊断 | [abi/](../../../crates/mps-jni/src/abi) |
| anvilkit 桥（feature） | `anvilkit/` |

**两条落位规则**（都写在 `lib.rs` 里）：入口调用的模块决定**领域**（`cosmos/` 或 `rapier/<domain>.rs`）；Java 方法名的第一个动词决定**用途**——`Create`/`Build`/`Insert` → `lifecycle`，`Set`/`Get`/`Is` → `state`，`Step`/`Apply` → `simulate`，`Ray`/`Cast`/`Project` → `query`，`Read`/`Copy`/`Snapshot` → `readback`，`Event`/`Sensor` → `events`，`LastError`/`Version` → `diagnostics`。

## 不能破坏

- 导出符号是 `Java_org_polaris2023_mps_MPSNative_<method>`，所以 Java 类必须正好叫 `org.polaris2023.mps.MPSNative`。包名写错只在运行期变成 `UnsatisfiedLinkError`。
- 每个 `extern "system"` 函数体都要有 `ffi_guard`，或者直接展开成那三个宏之一（宏自身的函数体另行校验）。
- **`grep 'extern "system" fn'` 只有 7 行，不是 940** —— 接口是宏生成的。别用这个 grep 估算 JNI 面大小，读生成出来的 `native` 声明清单。
- Java 声明与值类都是生成物，不要手写。

## 怎么验证

`crates/mps-test/src/jni/`，加上 [crates/mps-test/java](../../../crates/mps-test/java) 下的 Java fixture —— 一个场景一个目录，`MPSNative.java` 只放声明，`MPSTest.java` 是程序本体。

## 怎么改

1. 用 `jni!` 按上面两条规则选定的文件里写入口。
2. 句柄一律经 `helper.rs` 解析（不要直接强转 `long`），按值传入的指针参数要判空。
3. 生成声明：`cargo run -p xtask -- gen-java-natives`。
4. 在 `mps-test/src/jni/` 补镜像测试；新场景再补一个 fixture 目录。
5. `cargo run -p xtask -- verify`：`javagen` 与 JNI 签名守卫会抓到漂移。
