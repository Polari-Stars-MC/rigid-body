# mps-formula — 纯公式层

**索引** [agent-map-zh.md](../../agent-map-zh.md) · **English** [mps-formula.md](../../agent-map/formula/mps-formula.md) · **相邻** [mps-core](../core/mps-core.md)、[mps-cosmos](../cosmos/mps-cosmos.md)

**负责** 全部纯计算：经典力学、连续介质、光学、量子、天体物理、热力学、航天、旋翼，以及"一位科学家一个文件"的公式归属。42k 行、157 个文件、163 个 C 导出、979 个公开函数、147 个公式子模块。

**入口** [lib.rs](../../../crates/mps-formula/src/lib.rs) —— 按字母排序的 `pub mod` 列表，它本身就是目录。**依赖** 只有 `mps-bindgen-macro`。**禁止** rapier、handle、仲裁区。

## 文件在哪

| 主题 | 路径 |
| --- | --- |
| 到底有哪些模块 | [lib.rs](../../../crates/mps-formula/src/lib.rs) |
| 物理/工程方程 | 顶层 `*.rs`（`acoustics`、`astrophysics`、`math`、`thermodynamics`、`quantum`、`plasma`…） |
| 常量、天体、卫星 | [celestial_data.rs](../../../crates/mps-formula/src/celestial_data.rs)、`constants.rs` |
| 星历 | [ephemeris.rs](../../../crates/mps-formula/src/ephemeris.rs)、`ephemeris_bodies.rs` |
| 一位科学家一个文件、按学科分组 | [scientists/mod.rs](../../../crates/mps-formula/src/scientists/mod.rs)、`disciplines/` |
| 轨道 / 发射 / 通信 / 热控方程 | [spaceflight/mod.rs](../../../crates/mps-formula/src/spaceflight/mod.rs) |
| 旋翼方程 | [rotor/mod.rs](../../../crates/mps-formula/src/rotor/mod.rs) |
| C 接口与值类型 | [ffi/mod.rs](../../../crates/mps-formula/src/ffi/mod.rs)、`ffi/types/` |

## 不能破坏

- **数值定义域**（[domain.rs](../../../crates/mps-formula/src/domain.rs)）：输入必须有限、结果必须有限，失败用 `Option` / `Result` 加 `FormulaError`。校验**绝不**读写 FFI 错误槽——只有 `ffi` 边界才报错误码。
- **签名里不出现 rapier 类型、handle、仲裁区**。这一条是 `mps-core` 与 `mps-cosmos` 能互不依赖的前提。
- 新模块要同时有 `pub mod`（字母序位置）和镜像文件；镜像放 `formula/` 还是 `rapier/`，由 [mps-test](../test/mps-test.md) 的并集规则决定。

## 怎么验证

`crates/mps-test/src/formula/`，加上 `rapier/` 下那 ~25 个被 `mps-core` 重新导出的名字对应的镜像。

## 怎么改

1. 在 `crates/mps-formula/src/` 下加模块，在 [lib.rs](../../../crates/mps-formula/src/lib.rs) 里 `pub mod`。
2. 先写 `//!` 头：算什么、单位、拒绝什么。
3. 只有宿主需要时才经 `ffi/` 导出；新值类型加到 `ffi/types/`。
4. 补镜像测试；函数数变化时跑 `cargo run -p xtask -- dump-metrics` 和 `... -- readme-metrics`。
5. `cargo test -p mps-test --no-default-features --features guards formula`。
