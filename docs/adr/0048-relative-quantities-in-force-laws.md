# 0048 — 相对量才是物理量：力律不接收绝对坐标

## 背景

[ADR-0042](0042-hyperreal-availability-boundary.md)~[0047](0047-rapier-f128-feasibility.md) 处理的是
「精度用哪个标量」。另一条轴是**尺度**：要把体系推到全宇宙（1 m ~ 1e27 m），
先要把「绝对坐标」这个概念从力律边界上拿掉。

现状的问题不在数值本身，而在**类型**：`point_mass_acceleration(position, gm)`、
`celestial_acceleration(position, src)` 这些入口接收的是 `Vector`，而物理上它们
只依赖**两个状态之差**。相对位矢被藏在函数体第一行：

```text
celestial_acceleration(pos, src):
    let d = pos - src.position;   // ← 调用方看不见这一步
```

后果是三件事：

1. 编译器不会问「你传的是坐标还是位移」，新代码可以合法地把坐标传给力律；
2. 浮动原点重定心（[ADR-0046](0046-lossless-precision-stages.md) §2）的正确性依赖
   「所有力律只用相对量」这条**口头约定**，而不是类型；
3. 将来做多参考系（`Frame` 图）时，最需要审查的地方（力律是否跨系混用坐标）
   恰好没有任何编译期信号。

本 ADR 是「全宇宙尺度」阶梯的 P0：**零 ABI、零数值变化、只加类型**。

## 决定

### 1. 两个类型：`Position` 与 `Offset`

`crates/mps-cosmos/src/offset.rs`（新模块）：

| 类型 | 含义 | 允许的运算 |
| --- | --- | --- |
| `Position` | 某参考系里的绝对坐标 | 只允许 `Position - Position → Offset`；与 `Offset` 加减得 `Position`；`distance_to` 返回标量 |
| `Offset` | 两个状态之差（位移） | 加法、取反、标量乘除、点积、模长、`rotated`（本体局部 → 世界位移） |

两者都是 `#[repr(transparent)]` 的 `Vector` 包装：`size_of` / `align_of` 不变，
构造与解包都是零成本（守门测试 `wrappers_are_layout_transparent`）。

**刻意不提供的 API**：`Offset` 没有 `From<Vector>` / `From<Position>` 的隐式转换。
位移必须显式来自 `Offset::between(a, b)`（两个坐标之差）或
`Offset::from_vector(v)`（文档写明、可 grep 的边界转换，只给积分增量、本体局部
偏移这类**本来就是位移**的向量用）。守门测试 `offset_has_no_implicit_coordinate_conversions`
钉住这条。

### 2. 力律签名收窄

`crates/mps-cosmos/src/gravity.rs` 的五个加速度入口：

| 入口 | 位矢参数 | 理由 |
| --- | --- | --- |
| `point_mass_acceleration` | `Offset` | 纯力律，只依赖 `d` |
| `point_mass_acceleration_softened` | `Offset` | 同上 |
| `point_mass_acceleration_with_softening` | `Offset` | 同上 |
| `celestial_acceleration` | `Offset` | 同上；函数体内**不得**再出现 `source.position` |
| `n_body_acceleration` | `probe: Position` | 需要逐源形成位移，是唯一合法的坐标入口 |

`CelestialSource::offset_to(probe)` 负责形成 `probe - source.position`：减法
发生在调用方看得见的地方，`recenter` 的平移不变性因此是结构性的，而不是
「因为函数体里恰好减了一下」。

`integrator` 侧同构：`total_acceleration` / `accel_routable` /
`celestial_segment` / `n_body_acceleration_reduce` / `far_field_monopole_simd`
接收 `Position`，段内每处 `r_j - probe` 改成 `Offset::between(r_j, probe)`。
`add_perturbation_segment` 的太阳方向同样走 `Offset::between(probe, sun_position)`。

### 3. 守门

`crates/mps-test/src/cosmos/offset.rs` 三组断言：

- **零成本**：`size_of` / `align_of` 与 `Vector` 一致；
- **逐位一致**：`Offset::between(a,b)` 与裸 `a - b` 位模式相同；**整个世界平移
  2^40 m 后，天体引力与 n-body 的输出逐位不变**（这是 `recenter` 成立的前提，
  也是「P0 没改数值」的证据）；
- **类型边界**：静态扫描 `gravity.rs`——五个入口必须按上表取 `Offset`/`Position`，
  签名不得出现裸 `Vector`，`celestial_acceleration` 体内不得出现 `source.position`，
  且未来新增的任何名字含 `acceleration` 的 `pub fn` 都自动受同一规则约束。

## 后果

- **不改 ABI、不改 arena、不改头文件、不改任何数值**：`cosmos.h`、
  `COSMOS_ARENA_VERSION`、Java fixture、`metrics.rs` 全部不动。这是硬约束，也是
  P0 能先做的原因。
- 代码读法变了：以前「这是坐标还是位移」靠变量名，现在靠类型。`to_vector()` /
  `from_vector()` 是两个边界，`grep from_vector` 就能列出所有降级点。
- **没有解决的事**：P0 只覆盖 `mps-cosmos` 的引力和积分面。`mps-core` 的力律
  （`forces.rs`、`terrain_gravity.rs` 等）仍走 `add_force` 路径，签名穿过 rapier
  fork 的力容器，留给 P1（浮动原点 + 参考系）一起收。
- **也没有解决**：绝对坐标的位宽（1e27 m 处 f64 的 ulp 是 2.2e10 m）、arena 布局、
  多参考系、时间历元。P0 只把「力律只用相对量」从约定变成类型；「世界能有多大」
  仍由 P1 的参考系图决定。
- 已知未覆盖：`Position` 不携带参考系标签，所以「两个坐标是否同一个 frame」在
  P0 里仍然靠调用方约定。类型系统能拒绝「坐标当位移」，暂时不拒绝「跨系相减」；
  后者需要 P1 的 `Frame` 类型（届时 `Offset::between` 会变成
  `Offset::between_in(frame, a, b)`）。

## 相关代码

- `crates/mps-cosmos/src/offset.rs`（`Position` / `Offset`，新模块）
- `crates/mps-cosmos/src/gravity.rs`（五个加速度入口 + `CelestialSource::offset_to`）
- `crates/mps-cosmos/src/integrator.rs`（`total_acceleration` 与三段函数）
- `crates/mps-cosmos/src/world.rs`（`explicit_substep` / `apply_forces` 的坐标降级点）
- `crates/mps-test/src/cosmos/offset.rs`（零成本 / 逐位一致 / 类型边界三组守门）
- `crates/mps-test/src/cosmos/gravity.rs`、`integrator.rs`、`world.rs`、`drift_matrix.rs`、
  `long_orbit.rs`（调用点迁移）
- [ADR-0046](0046-lossless-precision-stages.md) §2（浮动原点：P0 是它的类型前提）