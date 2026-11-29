# 0049 — 参考系图：多尺度共存靠坐标系，不靠更宽的浮点

## 背景

[ADR-0046](0046-lossless-precision-stages.md) §2 的浮动原点解决了「**整个场景**离原点
太远」：`recenter` 把全世界平移，让所有体都待在 f64 表示得好的区间里。

它解决不了另一件事：**场景本身跨度太大**。`1e6 m` 的飞船与 `1e26 m` 的星系在同一个
世界系里，`recenter` 只是两者一起平移，间距不变——远处那个体仍然只有该量级的 ulp：

| 尺度 | 例子 | f64 分辨率 |
| --- | --- | ---: |
| 1e7 | MC 世界边缘 | 2.2e-9 m |
| 1.5e11 | 1 AU | 3.3e-5 m |
| 1e16 | 1 光年 | 2.2 m |
| 1e21 | 10 万光年 | 220 km |
| 1e26 | 10 Gly | **2.2e10 m** |

实测（`multiscale_frames_keep_local_precision_while_root_f64_goes_blind`）：飞船在
行星帧里 60 秒走出 452 km，而在根帧的 `1e26` 分量上**一个位都没变**。绝对坐标不是
「精度差一点」，是「这条轴上的动力学根本不存在」。

[ADR-0048](0048-relative-quantities-in-force-laws.md) 已经把力律收窄到
`Offset`（只吃相对量），本 ADR 回答下一个问题：**相对量相对谁**。

## 决定

### 1. 参考系是树，偏移是 `Offset`

`crates/mps-cosmos/src/frames.rs`（新模块）：

```text
Frame { id, parent: Option<FrameId>, origin: Offset（相对父帧）, rotation: Option<Rotation> }
p_parent = origin + rotation * p_frame          // 唯一的变换约定
```

- 偏移复用 P0 的 `Offset`：帧原点与父帧原点之差本来就是位移，不是坐标。
- 允许**森林**（多个根）：两个不相关的星系各自一棵树，跨树求坐标返回
  `DifferentRoot`，而不是伪造一个「宇宙绝对坐标」。
- **不提供删除**：句柄不复用，缓存/录制里的旧帧不会冒充新帧
  （[ADR-0045](0045-lazy-shared-exact-values.md) 的同一条教训）。
- **深度上限 `MAX_FRAME_DEPTH = 3`**（根为 0，共 4 层）。每跳约 1 ulp 相对舍入，
  3 跳够表达「宇宙 → 星系 → 恒星系 → 行星」；再深应换解析传播，不是继续叠坐标系。

  > **2026-11-29 更新：已提升到 `6`**（[ADR-0054](0054-cosmos-frame-hierarchy.md)）。
  > 标准链是「宇宙 → 星系 → 星域 → 多星标定点 → 恒星 → 行星 → 卫星」，正好 6 跳。
  > 提升的前提是力评估改走**最近公共祖先**：深度不再腐蚀动力学，只有
  > `origin_in_root` 这条**缓存视图**会随深度变差，而它不许进力评估。本条下面
  > 「每跳约 1 ulp」的说法在这种用法下仍然成立，只是它约束的是缓存视图而不是物理。
  超限返回 `DepthExceeded`，非有限偏移返回 `NonFiniteOrigin`。

### 2. 跨帧换算走**最近公共祖先**，不走根

这是本轮最重要的实现细节，也是实测差异所在：

| 路线 | 飞船↔星系核心（真实 ~`1e16`） | 误差 |
| --- | --- | ---: |
| 各自换到根帧再相减 | `1.000015e16` 的 f64 差 | **~2.2e10 m**（`1e26` 的 ulp） |
| `separation`（公共祖先 = 星系帧） | 同上量级 | **~2 m**（`1e16` 的 ulp） |

差 7 个数量级。所以 `separation` / `position_in` 的实现是
`source → NCA → target`，`position_in_root` 只用于**显示**（它会在大尺度上丢有效位，
文档已写明）。

### 3. 层级闸门：祖先关系才允许直接相互作用

`can_interact(a, b)` = `a` 是 `b` 的祖先或反之。

- 「行星 ↔ 本地星系」是同一条链：允许，正是远场单极子要用的情形；
- 「地球 ↔ 火星」（兄弟帧）：不允许，它们的公共坐标是父帧，必须先显式换到父帧；
- 跨树：不允许，需要宿主显式建立桥接帧。

这只是**层级**闸门，不回答「距离多远」——近场阈值、软化半径仍由各物理模块决定。
把两层判据混在一起会让「同链但极远」和「跨链但极近」两种情形都判错。

### 4. P1 的边界：纯数学，不进 `CosmosWorld`

本阶段**不**改 `CosmosWorld`、不进 rapier、不加 C ABI。理由是跨帧体的世界集成本身
需要另外两块能力，缺一块就会静默算错：

1. **碰撞/求解排除**：rapier 的碰撞按世界坐标做，两个不同帧的体若都写进 rapier，
   会被当成「在同一个地方」；
2. **帧内状态通道**：多帧体的位置/速度不能只存在 rapier 的 `translation` 里。

这两块是 P2 的内容（对应 simulation domain + 帧内状态通道）。在此之前帧图是**库**
而不是世界的一部分，`CosmosWorld::step` 行为、arena、Java fixture 全部不变。

## 后果

- 「多尺度共存」有了可运行的解：每个尺度各自持有小坐标，相对精度 ~1e-16，
  不需要 `Dd`/`f128`，也不需要改 ABI。
- 绝对坐标的角色被明确降级：它能显示、能记日志，但**不能承载**跨尺度动力学。
  这与 [ADR-0048](0048-relative-quantities-in-force-laws.md) 是同一件事的两半：
  力律只吃位移，而位移要相对一个合适的帧算。
- 森林 + `DifferentRoot` 让「两片星系之间没有共同参考系」成为显式错误，
  而不是一个看起来很大的数。
- 已知未覆盖：
  - 帧是**静态**的。时间演化（行星自转、历元、线性漂移）留给 P2 的解析传播；
  - 只有平移+旋转，没有尺度因子/共动坐标（宇宙学尺度用 `mps-formula` 的 ΛCDM
    公式，不当作动力学坐标）；
  - `can_interact` 不含空间判据；
  - 没有把帧写进录制格式——带帧切换的重演要等 P2/P4 的事件段 v3。

## 相关代码

- `crates/mps-cosmos/src/frames.rs`（`FrameGraph` / `Frame` / `FrameId` / `FrameError`）
- `crates/mps-cosmos/src/offset.rs`（`Position` / `Offset`，帧偏移直接复用）
- `crates/mps-test/src/cosmos/frames.rs`（8 条守门：链式往返逐位、深度/非有限/跨树、
  兄弟帧闸门、多尺度盲区、换根逐位不变）
- [ADR-0048](0048-relative-quantities-in-force-laws.md)（力律只吃相对量，P0）
- [ADR-0046](0046-lossless-precision-stages.md) §2（浮动原点，单帧内的尺度问题）