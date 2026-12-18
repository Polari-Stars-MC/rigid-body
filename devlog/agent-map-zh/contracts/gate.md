# 门禁与生成物

**索引** [agent-map-zh.md](../../agent-map-zh.md) · **English** [gate.md](../../agent-map/contracts/gate.md) · 运行验收命令或碰生成物之前读这一页。

## 生成物——不要手改

| 生成物 | 生成器 | 由谁检查 |
| --- | --- | --- |
| [metrics.rs](../../../crates/mps-web/src/metrics.rs) | `cargo run -p xtask -- dump-metrics`（`--check` 只读） | `metrics` 步骤、[verify_metrics_sync](../../../crates/mps-test/src/guards/verify_metrics_sync.rs) |
| 两份 README 里被标记的规模表 | `cargo run -p xtask -- readme-metrics` | `readme-metrics` 步骤、[readme_metrics](../../../crates/mps-test/src/guards/readme_metrics.rs) |
| [rigid_body.h](../../../crates/mps-core/include/rigid_body.h)、[cosmos.h](../../../crates/mps-cosmos/include/cosmos.h)、[mps_unsafe.h](../../../crates/mps-unsafe/include/mps_unsafe.h) | 各 crate 的 `build.rs` 调 cbindgen | `headers`、`headers-cc`、`abi-audit` |
| Java 值类 | `cargo run -p xtask -- gen-java` | `javagen` |
| 权威 Java `native` 清单 | `cargo run -p xtask -- gen-java-natives` | JNI 签名守卫 |

经验规则：**凡是新增或删除测试、JNI 入口、C 导出的改动**，都要同时跑 `dump-metrics` **和** `readme-metrics`。

## 验收命令

```powershell
cargo run -p xtask -- verify            # 一条命令、一个退出码
cargo run -p xtask -- verify --list     # 12 步及其命令
cargo run -p xtask -- verify --keep-going --skip web-audit
```

| 步骤 | 内容 |
| --- | --- |
| `fmt` | 只格式化工作区成员（**绝不 `--all`**） |
| `clippy` | `--all-targets -D warnings` |
| `features` | `--all-features -D warnings`（门控 ABI 面只有这一步会编译） |
| `test` | 默认 feature 全量测试 |
| `build-release` | release 构建，顺带用 cbindgen 重新生成两个头文件 |
| `headers` | 生成头文件与全新构建结果逐字节一致 |
| `headers-cc` | 两个头文件能进同一个编译单元；门控导出提示与 ABI 守卫白名单一致 |
| `metrics` | `metrics.rs` 与生成器一致 |
| `javagen` | 重新生成 Java 值类并用 `javac` 真的编一遍 |
| `web-audit` | 站点 9 项检查（[mps-web](../web/mps-web.md)） |
| `abi-audit` | 头文件每条声明都能在所属 crate 找到 Rust 导出 |
| `readme-metrics` | 两份 README 规模表仍带生成计数 |

CI 用同一套检查、按 crate 拆开（[.github/workflows](../../../.github/workflows)）；门禁是全工作区视角。宿主缺少 `cc` / `javac` 是**点名工具的失败**，不是通过。

## 门禁红了怎么办

1. 只看失败的那一步，不要读整份日志；每步每个失败只打一行。
2. `headers` / `abi-audit` → 头文件与源码不一致：重建，不要改头文件。
3. `metrics` / `readme-metrics` → 跑生成器，把生成文件一起提交。
4. `test` → 失败的守卫会说明它钉的规则；见 [traps](traps.md) 与 [mps-test](../test/mps-test.md)。
