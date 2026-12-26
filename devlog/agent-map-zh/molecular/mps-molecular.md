# mps-molecular — 粒子演化与刚体耦合

**索引** [agent-map-zh.md](../../agent-map-zh.md) · **相邻页** [mps-formula](../formula/mps-formula.md)、[mps-core](../core/mps-core.md)、[mps-test](../test/mps-test.md)

**职责** 分子点粒子的时间演化：Lennard-Jones / Coulomb 对力、辛 Euler 步、
Berendsen 控温，以及与刚体交换反作用力的弹簧-阻尼链接。

**入口** [lib.rs](../../../crates/mps-molecular/src/lib.rs)。**依赖**
`mps-formula`；默认 `rigid-body` feature 额外依赖 `mps-core`，提供可选的
世界适配器。**不**拥有刚体世界，也不导出 C ABI。

## 文件在哪

| 主题 | 路径 |
| --- | --- |
| 公共接口与 feature 开关 | [lib.rs](../../../crates/mps-molecular/src/lib.rs) |
| 粒子与力场参数 | [particle.rs](../../../crates/mps-molecular/src/particle.rs) |
| 对力、积分器、控温 | [system.rs](../../../crates/mps-molecular/src/system.rs) |
| `RigidBodyAccess` 与 `BodyLink` | [coupling.rs](../../../crates/mps-molecular/src/coupling.rs) |
| `mps-core` 世界适配器 | [core_coupling.rs](../../../crates/mps-molecular/src/core_coupling.rs) |
| 镜像测试 | [mps-test molecular](../../../crates/mps-test/src/molecular/system.rs) |
| 可运行耦合示例 | [example](../../../crates/mps-test/examples/molecular_rigid_body_demo.rs) |

## 不能破坏

- 本 crate 不放 `#[cfg(test)]`；测试放在 `mps-test` 的 `molecular` feature 下。
- 分子层必须能在没有刚体世界时使用：`--no-default-features` 会移除
  `mps-core` 适配器。耦合 API 是 `RigidBodyAccess`，不是 Rapier 类型。
- 适配器读取刚体时会使用 `mps-core` 的错误槽；不要在不希望错误槽被改动的
  上下文里调用它。
- `step_coupled` 先校验全部 link，再写任何刚体反作用力；保持这个顺序，避免
  部分施加力。
- 积分器是确定性的；添加随机控温时必须先定义种子/转移契约。

## 怎么验证

`cargo test -p mps-test --lib molecular::system` 和
`cargo run -p mps-test --example molecular_rigid_body_demo`；示例会打印粒子与
刚体以相反动量运动。

## 怎么改

1. 在对应模块修改；粒子参数校验集中在 `Particle`。
2. 在 `crates/mps-test/src/molecular/` 增加镜像用例；`molecular` feature 已开启
   `core`，可用于真实适配器。
3. 测试数变化后运行 `cargo run -p xtask -- dump-metrics` 和 `... -- readme-metrics`，
   然后跑完整的 `xtask verify`。
