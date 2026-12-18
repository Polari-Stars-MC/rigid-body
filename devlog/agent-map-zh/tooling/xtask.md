# xtask — 门禁与生成器

**索引** [agent-map-zh.md](../../agent-map-zh.md) · **English** [xtask.md](../../agent-map/tooling/xtask.md) · **同类** [mps-build-common](mps-build-common.md)、[mps-bindgen-macro](mps-bindgen-macro.md)、[gate](../contracts/gate.md)

**负责** 唯一的验收命令，以及每个生成物的写入者。6.5k 行，`publish = false`，没有库目标——所以守卫只能复制它的扫描逻辑，这也是刻意的。

**入口** [main.rs](../../../crates/xtask/src/main.rs)。

## 文件在哪

| 子命令 | 模块 | 决定什么 |
| --- | --- | --- |
| `verify`（12 步） | [verify.rs](../../../crates/xtask/src/verify.rs) | "完成"的定义——见 [gate](../contracts/gate.md) |
| `dump-metrics`（`--check`） | [main.rs](../../../crates/xtask/src/main.rs) | `crates/mps-web/src/metrics.rs` |
| `readme-metrics` | [readme_metrics.rs](../../../crates/xtask/src/readme_metrics.rs) | 两份 README 里被标记的规模表 |
| `gen-java` | [gen_java.rs](../../../crates/xtask/src/gen_java.rs) | 由 `#[java_struct]` / `#[java_enum]` 生成 Java 值类 |
| `gen-java-natives` | [gen_java_natives.rs](../../../crates/xtask/src/gen_java_natives.rs) | 权威的 `native` 声明清单 |
| `web-audit` | [web_audit.rs](../../../crates/xtask/src/web_audit.rs) | 站点 9 项检查（键对齐、锚点、导航、id、统计数字、API 符号、变量键、占位符、未使用键） |
| `abi-audit` | [abi_audit.rs](../../../crates/xtask/src/abi_audit.rs) | 头文件里的每个符号都在所属 crate 存在，且参数个数一致 |

## 不能破坏

- **如实报告**。缺少 `cc` / `javac` 是"点名工具"的失败，不是通过；`--skip` 会让跳过项在汇总里保持可见，而不是伪装成跑过的检查。
- **步骤顺序有意义**：生成物检查排在构建之后，因为 cbindgen 只在 `build.rs` 里写头文件。
- **`fmt` 绝不能带 `--all`**：vendored 的 `rapier/` 有自己的基线。
- 这里的扫描逻辑若改动，要同步镜像它的守卫（[verify_metrics_sync.rs](../../../crates/mps-test/src/guards/verify_metrics_sync.rs)、[readme_metrics.rs](../../../crates/mps-test/src/guards/readme_metrics.rs)）；重复是刻意的，因为 `xtask` 没有能被依赖的库目标。

## 怎么验证

`cargo run -p xtask -- verify --list` 会打印每一步的确切命令与顺序。CI 用同一套步骤，按 crate 拆开，共用一个 `_crate.yml`（[.github/workflows](../../../.github/workflows)）。

## 怎么改

1. 新步骤 → 加进 `ALL_STEPS`、给出说明、在 CI 里镜像，并证明"生成物过期时它真的会红"。
2. 新生成物 → 和生成文件同一次提交落地，并登记进 [gate](../contracts/gate.md)。
3. 端到端重跑 `cargo run -p xtask -- verify`。
