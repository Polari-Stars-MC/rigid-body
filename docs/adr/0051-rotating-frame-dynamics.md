# 0051 — 转动帧的动力学：科氏 + 离心，只支持一级

## 背景

[ADR-0050](0050-frame-scoped-bodies.md) 给了帧作用域，但**明确拒绝**带姿态的帧承载
动力学（`RotatingFrameNotSupported`），理由是缺科氏力与离心力。那条拒绝是对的：
行星固连系是「多尺度到达」里最常用的帧（地面上的物体、大气、随行星转的卫星），
没有它，帧作用域只能用在恒星系这一层。

这条 ADR 补上那两个伪力，并划清一件必须划清的事：**伪力公式在嵌套转动下不成立**。

## 决定

### 1. 公式：帧内量直接算，不抬到根帧

角速度 `ω`（帧内度量，rad/s）的转动帧里：

```text
a_frame = a_inertial − 2·ω×v_frame − ω×(ω×r_frame)
           └─── 科氏 ───┘   └──── 离心 ────┘
```

两项都只用**帧内**量。这正是 ADR-0050 把帧内坐标定为权威值的直接好处：不需要
先把 `r`、`v` 抬到根帧（那会在大尺度上丢位，见 ADR-0050 §2 的算术表）。

欧拉力不出现：`ω` 在一步内视为常量（`dω/dt = 0`）。行星自转率的地质时间尺度上
这是可接受的；要建模潮汐自旋演化（`enable_tidal`）时它已是另一个量，不属于
帧角速度。

**伪力不进力律序列**：它们在 [`crate::integrator::total_acceleration`] 的结果上
**叠加**，不混进 `celestial_*` / `n_body_*` 的累加顺序。原因是离心项依赖绝对
`r_frame`，而 ADR-0048 的力律只接收 `Offset`——混进去会破那条分层。叠加位置在
`verlet_advance` 里，用**步首**的 `(r0, v0)` 冻结评估（与「阻力用 v0 评估」同阶
精度，且保持确定性）。

### 2. 静止帧必须整段短路

`a + Vector::ZERO` 会把 `-0.0` 归一成 `+0.0`（IEEE-754 的 `-0.0 + 0.0 = +0.0`），
加一次就破位一致。所以 `verlet_advance` 里是：

```rust
let inertial = ctx.rotational_inertial(r0, v0);
let spinning = inertial != Vector::ZERO;
let a0 = if spinning { a0 + inertial } else { a0 };
```

与 `AccelContext::frame_origin` 的零短同一理由——**不是优化，是正确性**。

### 3. 只支持一级转动，祖先在转就拒绝

两级嵌套转动的伪力：

```text
a_outer = a_inertial − 2·ω_out×(·) − ω_out×(ω_out×(·))
a_inner = a_outer 变换到 inner 帧 − 2·ω_in×(·) − ...
```

三项（`a`、`ω`、`r`）全都换了坐标系，需要逐跳变换。本 crate 没有那个实现，
所以 `assign` 返回 `NestedRotationNotSupported` / `COSMOS_FRAME_NESTED_ROTATION`。

**为什么拒绝而不是近似**：把各级角速度直接相加（`ω = ω_self + ω_parent`）在
**共轴**时恰好正确、非共轴时静默算错。共轴正是最常见的配置（行星自转轴与恒星系
黄道法向接近），所以这个近似会通过所有常规测试，然后在真实姿态数据上出错。
这是本仓库「显式失败优于静默错误」的同一取舍。

### 4. 帧姿态与时间线

`Frame` 现在有两个独立字段：

| 字段 | 含义 | 谁改 |
| --- | --- | --- |
| `rotation` | **当前**角度（相对父帧） | `step` 按 `ω·dt` 前进；`cosmos_frame_set_rotation` 可设初始历元角度 |
| `angular_velocity` | 角速度（父帧度量） | `cosmos_frame_set_angular_velocity`；`add_child_spinning` 建时给 |

`advance_rotations(dt)` 对每个 `ω ≠ 0` 的帧做 `rotation = from_scaled_axis(ω·dt) * rotation`，
在 `explicit_substep` 之**后**调用（与刚体位姿同一条时间线）。纯函数、无随机，
所以重演复现同样的 `dt` 序列必然给出逐位相同的姿态序列。

每帧独立前进：父帧转动**不会**自动带动子帧的 `rotation`。这让「行星固连系随行星
转」与「卫星惯性系不随行星转」两种配置都能表达——前者给子帧同样的 `ω`，后者给零。

### 5. 根帧速度

转动帧下帧内速度与根帧速度不同：

```text
v_root = v_frame + ω×r_frame
```

写回 `translation` 时位姿只要位置，但 `linvel` 必须换成 `v_root`——否则 arena
回读与宿主查询会看到「帧内动、世界不动」，诊断全错。`FrameScope::root_velocity`
负责这一项，`advance_framed_bodies` 的写回段用它。

## 后果

- **行星固连系可用了**：`cosmos_frame_add_child_spinning` 建帧、
  `cosmos_body_assign_frame_local` 划体，体就拿到科氏与离心。守门测试钉住符号：
  - 静止在 `+x`、`ω` 沿 `+z` → 离心沿 `+x` 推出；
  - 沿 `+x` 径向运动 → 科氏偏向 `−y`（右手系 `−2ω×v`）。
- **默认路径仍逐位不变**：`ω = 0` 时 `inertial` 为零，`spinning` 短路，`a0`/`a1`
  原样传递。ADR-0050 的 `empty_frame_scope_is_bit_identical_to_no_frame_scope` 与
  `framed_trajectory_is_bit_identical_to_root_equivalent` 继续绿——后者用的
  `2^40` 偏移 + 零 ω，正好覆盖「转动项不该出现」的那条路。
- **行为变更（有意）**：ADR-0050 的
  `rotating_frame_cannot_host_dynamics` 被删掉，替换成
  `spinning_frame_hosts_dynamics_and_gets_inertial_forces` +
  `coriolis_deflects_radial_motion` + `nested_rotation_is_rejected`。行为变了就改
  测试，而不是留着绿的错误断言。
- 新增 C ABI 4 个入口（`cosmos_frame_add_child_spinning` /
  `cosmos_frame_set_angular_velocity` / `cosmos_frame_set_rotation` /
  `cosmos_frame_angular_velocity_out`）+ 状态码 `COSMOS_FRAME_NESTED_ROTATION = 1008`。
  `COSMOS_FRAME_ROTATING = 1002` 保留但语义收窄：只在帧图本身不自洽时出现
  （旧宿主按它分支仍安全）。
- 已知未覆盖：
  - **嵌套转动**（祖先在转）——需要逐跳坐标变换，见 §3；
  - 欧拉力（`dω/dt ≠ 0`，例如潮汐自旋演化）——不属帧角速度；
  - 转动帧内的**碰撞**：rapier 的碰撞按根帧做，转动帧里的接触点要反变换回帧内，
    当前跨帧不做接触（ADR-0050 §5），同帧转动接触还没验；
  - `*Kahan` 模式下的转动帧（基座仍拒绝该模式）。

## 相关代码

- `crates/mps-cosmos/src/frames.rs`（`Frame::angular_velocity` / `is_spinning`、
  `add_child_spinning` / `set_angular_velocity` / `set_rotation` /
  `advance_rotations` / `check_single_level_rotation`、
  `FrameError::NestedRotationNotSupported`）
- `crates/mps-cosmos/src/frame_scope.rs`（`rotational_inertial_acceleration`、
  `FrameScope::inertial_acceleration` / `root_velocity` / `angular_velocity_of`）
- `crates/mps-cosmos/src/integrator.rs`（`AccelContext::frame_angular_velocity` /
  `rotational_inertial`、`verlet_advance` 的零短）
- `crates/mps-cosmos/src/world.rs`（`advance_framed_bodies` 的 ω 传递与 `v_root` 写回、
  `explicit_substep` 之后的 `advance_rotations`）
- `crates/mps-cosmos/src/ffi.rs`（4 个新入口 + `COSMOS_FRAME_NESTED_ROTATION`）
- `crates/mps-test/src/cosmos/frame_scope.rs`（3 条转动帧守门）
- `crates/mps-test/java/cosmos-reference-frame/`（端到端：离心推出、停转、嵌套拒绝）
- [ADR-0050](0050-frame-scoped-bodies.md)（帧内坐标是权威值）、
  [ADR-0049](0049-reference-frame-graph.md)（参考系图）、
  [ADR-0048](0048-relative-quantities-in-force-laws.md)（力律只接收位移）