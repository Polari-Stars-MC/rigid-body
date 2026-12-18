# mps-mode-abi — 访问模式契约

**索引** [agent-map-zh.md](../../agent-map-zh.md) · **English** [mps-mode-abi.md](../../agent-map/arena/mps-mode-abi.md) · **相邻** [mps-arena](mps-arena.md)、[mps-unsafe](mps-unsafe.md)、[mps-jni](../host/mps-jni.md)

**负责** 宿主库与可选模式库之间的握手：模式库发布的描述符（magic、ABI 版本、模式 id、名字、契约版本），以及宿主拒绝它时使用的状态码。1.0k 行，**零依赖**、无行为，自身不导出任何符号。

**入口** [lib.rs](../../../crates/mps-mode-abi/src/lib.rs)。

## 文件在哪

| 主题 | 路径 |
| --- | --- |
| 描述符类型与 `check_descriptor` | [lib.rs](../../../crates/mps-mode-abi/src/lib.rs) |
| 每个模式发布哪个符号 | 同文件的 `descriptor_symbol(mode)` |
| 谁在运行期解析它 | [mps-jni/src/modes.rs](../../../crates/mps-jni/src/modes.rs) |

## 不能破坏

- **保持零依赖、纯类型**。宿主与两个可选库都链接它，这里加依赖等于给三方都加。
- **一个模式一个符号**（`mps_arena_mode_descriptor_v1`、`mps_unsafe_mode_descriptor_v1`）才是两个库能同时链进一个二进制的原因；合成一个共享符号只会变成重复定义。
- 过期描述符必须能被拒绝：改契约版本，不要在结构体末尾偷偷加字段。

## 怎么验证

`crates/mps-test/src/mode_abi/` —— 状态码、名字助手，以及两个可选库真实发布的描述符（这是任何单一方都测不到的那一半）。

## 怎么改

1. 加字段或加状态码 → 升 `MODE_CONTRACT_VERSION`，并让旧检查器仍然诚实。
2. 同步两个描述符的生产者（[mps-arena](mps-arena.md)、[mps-unsafe](mps-unsafe.md)）和 [mps-jni](../host/mps-jni.md) 里的探测逻辑。
3. 重跑 `mps-test/src/mode_abi/` 与 JNI 模式测试。
