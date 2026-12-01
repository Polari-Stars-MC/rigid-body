# ADR-0060：带帧世界里 `recenter` 拒绝执行

- 状态：接受
- 日期：2026.8.25
- 相关：[ADR-0048](0048-relative-quantities-in-force-laws.md)（相对量）、[ADR-0050](0050-frame-scoped-bodies.md)（帧作用域）、[ADR-0054](0054-cosmos-frame-hierarchy.md)（帧层级）、[ADR-0055](0055-sector-lattice.md)（星域格点）、[ADR-0056](0056-universe-domain-lattice.md)（宇宙域格点）

## 背景

`CosmosWorld::recenter(pivot)` 是**平世界**时代的浮动原点设施：把所有坐标平移
`-pivot`，让 `f64` 重新回到小量。它在帧层级（ADR-0054）之前就存在。

帧层级落地后，「帧内小坐标」已经解决了大坐标问题——帧内永远是 `1 AU` / `1e3 km`
量级。但 `recenter` 仍然存在，而且它在带帧世界里的行为**从来没有被定义清楚**。

## 发现的两个真 bug

### 1. 带帧引力源被挪离帧原点

`recenter` 原来无差别地给所有天体源 `position += offset`。而
`CelestialSource::position` 在声明了 `frame` 时是**帧内**坐标
（见 `localize_celestials_for` 的同帧分支）。

实测：30 个恒星源的 `position` 从 `ZERO` 变成 `-1e9`，恒星被挪离自己的帧原点，
**引力直接算错且不报错**。（已在提交 `1029683` 修复：只平移 `frame == None` 的源。）

### 2. `translate_all` 深度累加

`origin` 是**相对父帧**的位移，`position_in_root` 把整条链加起来，而且
**不含根帧**（`match f.parent { None => return Ok(rotated), ... }`）。

原来 `translate_all` 给**每一层**帧原点都加 `offset`，于是深度 `d` 的帧在根坐标里
偏移 `d × offset`：

```text
深度 4 的帧（Universe → Domain → Galaxy → Sector → Star）
recenter(1e9) 之后 origin_in_root 偏移 = -4e9     ← 实测
期望                                   = -1e9
```

这个 bug 之所以长期没被发现，是因为**深度 1 的链上它恰好是对的**（根帧的 origin
从不参与求和，所以「每层都加」在深度 1 等价于「加一次」）。既有的
`recenter_moves_frames_not_frame_local_state` 用的正是一条深度 1 的链。

### 一个衍生问题：守卫条件

原来 `translate_all` 的调用被 `self.frames.is_active()` 保护，而
`is_active()` 的定义是「**至少有一个带帧刚体**」。所以一个只有帧树与天体源、
还没放飞船的世界会走不进来——第 1 步平移了刚体 `translation`、第 2 步平移了无帧源，
唯独帧原点不动。

## 决定

**`recenter` 在帧图非空的世界里拒绝执行**：不做任何修改，返回 `Vector::ZERO`。

新增 `CosmosWorld::recenter_supported()` 供宿主判定。`ZERO` 本身与「pivot 为零所以
无操作」无法区分，所以需要这个显式查询，而不是靠返回值猜。

平世界（无帧图）行为**完全不变**。

## 理由

1. **不需要**：带帧世界的精度由帧内小坐标保证。浮动原点存在的意义就是绕开大坐标，
   分层已经做到了。
2. **不安全**：`Sector` / `Domain` 帧的原点由绝对格点索引算出
   （`FrameGraph::add_sector` 用 `SectorLattice::origin_of`）。挪它会静默破坏
   「帧原点 == 格点原点」这条不变量，而归属判断（`sector_of` / `domain_of`）的语义
   建立在「格点是绝对锚」之上。
3. **做不到**：要让「所有帧的根位置都偏移 `offset`」，给每层加是 `d × offset`，
   给根帧加完全无效（根的 origin 从不被应用）。**没有一致解**。

   「只平移无帧源」是更糟的选项：刚体被改了、无帧源被改了，而帧原点与带帧源没改，
   世界被切成两半。

## `translate_all` 的保留语义

它是公开 API，仍然要正确。现在定义为：**只平移根帧的直接子帧**，于是每条链的
根位置恰好变化一次 `offset`。

已知限制（写进文档）：

- **根帧自身不能平移**——它**就是**原点，`origin` 字段从不被应用；
- **挂在根帧上的带帧刚体不跟着平移**——它的坐标已经是根坐标。这一条是
  `recenter` 拒绝执行的另一个理由：真有这种体时，「平移世界」这个概念本身不自洽。

## 守门

| 测试 | 抓什么 |
| --- | --- |
| `frame_scope::recenter_is_refused_in_a_framed_world` | 拒绝 + 一切逐位不变 + 后续步进正常 |
| `gravity::recenter_is_refused_when_frames_exist` | 拒绝时**任何**源都不动（不是改一半） |
| `gravity::recenter_still_works_in_a_flat_world` | 平世界行为不变 |
| `gravity::refused_recenter_does_not_partially_mutate_frames` | 深度 4 帧原点逐位不变 + 星域原点仍等于格点原点 |
| `frames::translate_all_shifts_each_chain_by_exactly_once` | 深度 4 链只偏移一次（变异体给出 `got 200`） |

变异验证：把 `translate_all` 退回「平移每层」，最后一条给出
`frame 1: root origin must shift by exactly one offset (100), got 200`。

## 教训

**「深度 1 上正确」是最容易骗过测试的形状。** 既有的 `recenter` 测试用一条
`root → planet` 的链，在那个形状上「每层都加」与「只加一次」等价，于是 bug 藏了
整个帧层级的开发周期。加了恒星系（深度 4）之后它立刻露出来。

写守门测试时要问：**这个断言在最短的那条链上还成立吗？** 如果成立，它就没有测到
层级本身的性质。
