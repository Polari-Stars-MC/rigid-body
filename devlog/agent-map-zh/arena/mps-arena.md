# mps-arena — 共享内存仲裁协议

**索引** [agent-map-zh.md](../../agent-map-zh.md) · **English** [mps-arena.md](../../agent-map/arena/mps-arena.md) · **相邻** [mps-mode-abi](mps-mode-abi.md)、[mps-unsafe](mps-unsafe.md)、[mps-core](../core/mps-core.md)、[mps-cosmos](../cosmos/mps-cosmos.md)

**负责** 两个仲裁区共同遵守的协议，仅此而已。不含物理、不含 rapier、不含 handle 类型：头文件线格式、SPSC 命令环、1 GiB 分段、槽写入器、句柄映射，以及唯一那条按记录驱动整帧发布的入口。4.6k 行，零工作区依赖。

**入口** [lib.rs](../../../crates/mps-arena/src/lib.rs)。每个 crate 自己的数字（magic、版本、步长、容量）以 `ArenaSpec` 形式传入，这里不硬编码任何一方的布局。

## 文件在哪

| 主题 | 路径 |
| --- | --- |
| 头字段偏移、标志位、命令握手 | [header.rs](../../../crates/mps-arena/src/header.rs) |
| 命令编号、参数个数、`ArenaSpec` | [layout.rs](../../../crates/mps-arena/src/layout.rs) |
| 命令环的 drain / reset / 溢出 / 拒绝计数 | [ring.rs](../../../crates/mps-arena/src/ring.rs) |
| 分段（1 GiB，最多 1024 段） | [segments.rs](../../../crates/mps-arena/src/segments.rs) |
| 槽写入器、冷记录、句柄映射 | [holes.rs](../../../crates/mps-arena/src/holes.rs) |
| `mps_arena_publish_frame_v1` | [publish.rs](../../../crates/mps-arena/src/publish.rs) |

| 数字 | 值 |
| --- | --- |
| 区域头 / core 帧头 | 128 B / 176 B |
| core body slot、冷记录 | 144 B、64 B |
| core collider / joint / event 槽 | 96 B / 128 B / 64 B |
| cosmos 头、body slot | 128 B、256 B |
| 命令槽、命令协议版本 | 64 B、**3** |
| core 布局版本 / cosmos | **7** / **5** |

## 不能破坏

- **偏移即 ABI**。只能新增公开字，不能移动或复用。按 `rigid_body.h` 编译的宿主会直接读这些数字。
- **一套协议、两份载荷**。线格式的修正放在这里，两个仲裁区一起受益；载荷写入器放在各自的 crate。命令环曾经分裂成"同一次宿主写入在两边含义不同"——这正是本 crate 存在的理由。
- 某个 flavour 没有的区域是容量 0、步长 0；宿主读到偏移 0 就当作"不存在"。
- `ARENA_VERSION` 在 `cosmos.h` 里改名为 `COSMOS_ARENA_VERSION`，否则两个头文件里的宏会冲突。

## 怎么验证

`crates/mps-test/src/arena/` 钉的是协议本身（头偏移、命令编号、环行为、分段算术），并把公开的 body slot 布局与真实写入器对齐。

## 怎么改

1. 协议改动 → 本 crate；某个 crate 的数字 → 该仲裁区的 `ArenaSpec`。
2. 升对应仲裁区版本（命令改动还要升 `MPS_CMD_PROTOCOL_VERSION`），并升 [mps-ffm](../host/mps-ffm.md) 的 `ABI_VERSION`。
3. 同步 [mps-unsafe](mps-unsafe.md) 的元数据面和手写 Java 访问类。
4. 补 `arena/`、`unsafe_/` 以及对应载荷 crate 的镜像测试，再跑门禁。
