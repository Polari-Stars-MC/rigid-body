# mps-unsafe — `sun.misc.Unsafe` 访问器

**索引** [agent-map-zh.md](../../agent-map-zh.md) · **English** [mps-unsafe.md](../../agent-map/arena/mps-unsafe.md) · **相邻** [mps-arena](mps-arena.md)、[mps-mode-abi](mps-mode-abi.md)

**负责** 给不能用 `java.lang.foreign` 的 JDK 8 / Android 宿主准备元数据面：两个 flavour 的字段偏移与步长、标志位握手、以及两个手写 Java 类。3.4k 行、6 个 C 入口。

**入口** [lib.rs](../../../crates/mps-unsafe/src/lib.rs) · **头文件** [mps_unsafe.h](../../../crates/mps-unsafe/include/mps_unsafe.h) · **表** [layout.rs](../../../crates/mps-unsafe/src/layout.rs)。

## 文件在哪

| 主题 | 路径 |
| --- | --- |
| body slot 表、flavour id、变更位 | [layout.rs](../../../crates/mps-unsafe/src/layout.rs) |
| C 入口（`mps_unsafe_*`） | `abi.rs` |
| Java 访问类（内存 + 仲裁区） | [java/org/polaris2023/](../../../crates/mps-unsafe/java) |
| 对外公布的数字 | [mps_unsafe.h](../../../crates/mps-unsafe/include/mps_unsafe.h) |

## 不能破坏

- **每个公开偏移都必须和真实写入器一致**。镜像是靠"用两个仲裁区各自的 flush 路径写一个刚体，再按这些偏移读回字节"来交叉验证的。
- **头文件必须能按 C11 和 C++ 编译**。所以 `BodySlotLayout` 实例、`HEADER_WORDS` 和描述符符号都在 [cbindgen.toml](../../../crates/mps-unsafe/cbindgen.toml) 里 `[export] exclude`：cbindgen 会把它们渲染成 C99 复合字面量，或渲染成一个它无法命名的类型。
- 本 crate 只依赖 `mps-arena`：不含物理、不含 JNI、自己没有仲裁区。

## 怎么验证

`crates/mps-test/src/unsafe_/` —— 布局测试，加上两条把表钉到真实发布器上的跨 crate 检查。

## 怎么改

1. 先改 [mps-arena](mps-arena.md) 或载荷 crate 的布局。
2. 再改 [layout.rs](../../../crates/mps-unsafe/src/layout.rs)；如果新常量要公开，同时改 cbindgen 的 `[export] include`。
3. 更新 Java 访问类、升契约版本，重跑镜像。
