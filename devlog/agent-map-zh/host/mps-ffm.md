# mps-ffm — ABI 探针

**索引** [agent-map-zh.md](../../agent-map-zh.md) · **English** [mps-ffm.md](../../agent-map/host/mps-ffm.md) · **相邻** [mps-jni](mps-jni.md)、[mps-core](../core/mps-core.md)

**负责** 给 JVM 先加载、用来确认接口面没变的小 cdylib：`abi_version`、`abi_supports_ffm`、`abi_supports_jni`，以及给"直接调用 `mps-formula` 入口"的宿主用的错误通道（`last_error_*`、`error_code_name`）。0.3k 行。

**入口** [lib.rs](../../../crates/mps-ffm/src/lib.rs)。

## 文件在哪

| 主题 | 路径 |
| --- | --- |
| 探针入口与版本历史 | [lib.rs](../../../crates/mps-ffm/src/lib.rs) |
| 版本号保护了什么 | [cross-crate](../contracts/cross-crate.md) |
| arena feature 协商 | [mps-core](../core/mps-core.md) |

## 不能破坏

- **`ABI_VERSION` 是 5**，覆盖整个接口面而不是某个 crate。升它是有意的动作：`lib.rs` 的版本历史记录了哪次改动逼出了哪次升版（域层级、命令协议、槽步长）。
- **错误槽是线程本地、且按 cdylib 实例独立**。JVM 同时加载 `libmps` 和本探针时有两个槽，必须从产生错误的那一侧读 `last_error_*`。
- 必须**显式**要求 arena feature（`default-features = false` 加自己的 feature），否则裁剪过的宿主会被 feature 合并悄悄塞回 arena。

## 怎么验证

`crates/mps-test/src/ffm/` —— 探针契约、版本一致性、arena 兼容性探测。

## 怎么改

1. 即便只是新增符号，也要做版本决定并记进历史表。
2. 破坏性改动 → 升 `ABI_VERSION`、更新历史、在变更记录里写明。
3. 重跑 `mps-test/src/ffm/` 和门禁。
