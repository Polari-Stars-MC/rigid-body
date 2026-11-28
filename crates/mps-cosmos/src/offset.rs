//! 坐标与位移的类型层：**相对量才是物理量**（[ADR-0048] P0）。
//!
//! 本模块只做一件事：让「绝对坐标」与「两状态之差」在类型上分开，使力律
//! 无法接收绝对坐标。它不改任何数值、不改任何 ABI、不改任何存储布局——
//! 两个类型都是 `#[repr(transparent)]` 的 `Vector` 包装，`to_vector()` /
//! `from_vector()` 是编译期零成本的。
//!
//! # 为什么需要它
//!
//! 力律在数学上只依赖**两个状态之差**：`a = -GM·d/|d|³` 里的 `d` 是
//! `probe - source`，不是 `probe`。但改动前的实现把「相对位矢」藏在函数体
//! 第一行（`let position = position - source.position;`），于是：
//!
//! - 调用方可以传任何一个 `Vector`，编译器不会问「这是坐标还是位移」；
//! - 想在 `1e27 m` 处算一个 `1 AU` 尺度的近场引力时，减法发生在函数体内部，
//!   调用方看不到「这一步必须用相对量」，也就无从审查；
//! - 浮动原点（`CosmosWorld::recenter`）的正确性依赖「全部力律只用相对量」
//!   这条口头约定，而不是类型。
//!
//! 现在位移是类型：力律签名里出现 `Offset`，绝对坐标是 `Position`，
//! `Position - Position -> Offset` 是唯一从坐标得到位移的途径。
//!
//! # 边界（这条是刻意的，不是遗漏）
//!
//! - `Position::from_vector` / `Offset::to_vector` 是**与宿主/第三方库的边界**
//!   （rapier 的 `translation()`、`mps_formula::ffi::Vec3`、以及 `Vec3` 形态的
//!   积子）。它们显式、可 grep，不会被静默调用。
//! - `Offset::from_vector` 只用于**本来就是位移**的向量（`v·dt` 的积分增量、
//!   本体局部偏移、姿态旋转后的偏移）。不要把坐标往里塞；守门测试
//!   `no_absolute_position_in_force_laws` 钉住力律那一侧，这一侧靠审查——
//!   因为唯一能自动判定的信息（类型）已经用掉了。
//!
//! [ADR-0048]: ../../../docs/adr/0048-relative-quantities-in-force-laws.md

use rapier3d::prelude::{Rotation, Vector};

/// 某个参考系里的**绝对坐标**（米）。
///
/// 它只有一个有意义的运算：与另一个 `Position` 相减，得到 [`Offset`]。
/// 把两个坐标相加、或把坐标乘上标量，在物理上没有定义——这正是本类型不
/// 实现 `Add` / `Mul<f64>` 的原因。
///
/// 坐标属于哪个参考系由**调用方**约定（当前 cosmos 是单一世界系 + 浮动原点
/// 重定心；多参考系是 [ADR-0048] 后续阶段的事）。本类型不携带参考系标签：
/// P0 只要求「力律不接收坐标」，不要求类型系统证明「两个坐标同系」。
///
/// [ADR-0048]: ../../../docs/adr/0048-relative-quantities-in-force-laws.md
#[repr(transparent)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Position(Vector);

/// 两个 [`Position`] 之间的**位移**（米），即 `a - b`。
///
/// 力律只接收这个类型：[`crate::gravity::celestial_acceleration`]、
/// [`crate::gravity::point_mass_acceleration`] 及其软化变体、
/// [`crate::gravity::n_body_acceleration`] 内部逐源形成的位移。
///
/// 它支持位移该有的运算（加法、取反、标量乘除、点积、模长），并且支持与
/// [`Position`] 相加得到新坐标（`p + d` 是「沿 d 走一步」），但**不能**由
/// 一个坐标直接构造——`Offset::between(a, b)` 是唯一从坐标得到位移的途径。
#[repr(transparent)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Offset(Vector);

impl Position {
    /// 世界原点（当前单世界系下的 `(0, 0, 0)`）。
    pub const ORIGIN: Self = Self(Vector::ZERO);

    /// 由分量构造一个坐标。只应在「确实是一个位置」的地方用（测试、宿主
    /// 输入、天体表初始化），不要用它把位移伪装成坐标。
    #[inline]
    pub fn new(x: f64, y: f64, z: f64) -> Self {
        Self(Vector::new(x, y, z))
    }

    /// 边界转换：rapier 的位姿 / 公式层 `Vec3` → 坐标。
    ///
    /// 零成本（`#[repr(transparent)]`）。这是「外部世界说这是位置」的唯一
    /// 入口，调用点本身就是审查点。
    #[inline]
    pub fn from_vector(v: Vector) -> Self {
        Self(v)
    }

    /// 边界转换：坐标 → rapier / 公式层要的 `Vector`（写回 `translation`、
    /// 传给只接受 `Vec3` 的积子）。
    #[inline]
    pub fn to_vector(self) -> Vector {
        self.0
    }

    /// 三个字段的只读访问（公式层要分量、序列化要分量时用）。
    #[inline]
    pub fn xyz(self) -> (f64, f64, f64) {
        (self.0.x, self.0.y, self.0.z)
    }

    /// 到另一个坐标的位移 `other - self`（**从 `self` 指向 `other`**）。
    ///
    /// 与 [`Offset::between`] 的区别只是符号约定，两处都写清了方向：
    /// 力律要的通常是「从源指向探针」，即 `probe.separation_from(source)`。
    #[inline]
    pub fn separation_from(self, source: Position) -> Offset {
        Offset::between(self, source)
    }

    /// 到另一个坐标的距离（米）。只返回标量，因此不破坏「坐标不能参与
    /// 向量运算」的约束。
    #[inline]
    pub fn distance_to(self, other: Position) -> f64 {
        self.separation_from(other).length()
    }

    /// 是否三分量都有限。坐标来自宿主输入，`NaN/Inf` 必须在进入物理前拒绝。
    #[inline]
    pub fn is_finite(self) -> bool {
        self.0.x.is_finite() && self.0.y.is_finite() && self.0.z.is_finite()
    }
}

impl Offset {
    /// 零位移。
    pub const ZERO: Self = Self(Vector::ZERO);

    /// 由分量构造一个位移（测试、已知偏移、本体局部偏移）。
    #[inline]
    pub fn new(x: f64, y: f64, z: f64) -> Self {
        Self(Vector::new(x, y, z))
    }

    /// `a - b`：从 `b` 指向 `a` 的位移。
    ///
    /// 这是**唯一**从两个坐标得到位移的途径，也是力律保持「只用相对量」的
    /// 关键：减法发生在调用方看得见的地方，而不是被藏在力律函数体里。
    #[inline]
    pub fn between(a: Position, b: Position) -> Self {
        Self(a.to_vector() - b.to_vector())
    }

    /// 边界转换：本来就是位移的 `Vector` → 位移。
    ///
    /// 只用于积分增量（`v·dt`）、本体局部偏移、姿态变换后的偏移。**不要**
    /// 把坐标塞进来；那种情况用 [`Offset::between`]。
    #[inline]
    pub fn from_vector(v: Vector) -> Self {
        Self(v)
    }

    /// 边界转换：位移 → `Vector`（公式层只接受 `Vec3` 时）。
    #[inline]
    pub fn to_vector(self) -> Vector {
        self.0
    }

    /// 三分量只读访问。
    #[inline]
    pub fn xyz(self) -> (f64, f64, f64) {
        (self.0.x, self.0.y, self.0.z)
    }

    /// 把**本体局部**位移旋转到世界系（只旋转、不平移）。
    ///
    /// 用于不规则质量分布的离散质点：`local_offset` 是本体局部坐标，
    /// 乘上源的姿态即世界系位移。
    #[inline]
    pub fn rotated(local: Vector, rotation: Rotation) -> Self {
        Self(rotation * local)
    }

    /// 点积。
    #[inline]
    pub fn dot(self, other: Offset) -> f64 {
        self.0.dot(other.0)
    }

    /// 模长平方（米²）。
    #[inline]
    pub fn length_squared(self) -> f64 {
        self.0.length_squared()
    }

    /// 模长（米）。
    #[inline]
    pub fn length(self) -> f64 {
        self.0.length()
    }

    /// 三分量是否有限。
    #[inline]
    pub fn is_finite(self) -> bool {
        self.0.x.is_finite() && self.0.y.is_finite() && self.0.z.is_finite()
    }

    /// 是否精确为零位移（三分量都是 `+0.0`）。
    ///
    /// **不是**风格判断：`Position + Offset::ZERO` 会把坐标里的 `-0.0` 归一成
    /// `+0.0`（IEEE-754 的 `-0.0 + 0.0 = +0.0`）。不在乎的地方无所谓，但在
    /// 「加了帧作用域之后，未分帧的体必须逐位不变」这条不变式上，热路径要
    /// 用本方法短路掉这次加法。见 [ADR-0050]。
    ///
    /// [ADR-0050]: ../../../docs/adr/0050-frame-scoped-bodies.md
    #[inline]
    pub fn is_zero(self) -> bool {
        self.0.x == 0.0 && self.0.y == 0.0 && self.0.z == 0.0
    }
}

impl core::ops::Sub for Position {
    type Output = Offset;
    #[inline]
    fn sub(self, rhs: Position) -> Offset {
        Offset(self.0 - rhs.0)
    }
}

impl core::ops::Add<Offset> for Position {
    type Output = Position;
    #[inline]
    fn add(self, rhs: Offset) -> Position {
        Position(self.0 + rhs.0)
    }
}

impl core::ops::Sub<Offset> for Position {
    type Output = Position;
    #[inline]
    fn sub(self, rhs: Offset) -> Position {
        Position(self.0 - rhs.0)
    }
}

impl core::ops::Add for Offset {
    type Output = Offset;
    #[inline]
    fn add(self, rhs: Offset) -> Offset {
        Offset(self.0 + rhs.0)
    }
}

impl core::ops::Sub for Offset {
    type Output = Offset;
    #[inline]
    fn sub(self, rhs: Offset) -> Offset {
        Offset(self.0 - rhs.0)
    }
}

impl core::ops::Neg for Offset {
    type Output = Offset;
    #[inline]
    fn neg(self) -> Offset {
        Offset(-self.0)
    }
}

impl core::ops::Mul<f64> for Offset {
    type Output = Offset;
    #[inline]
    fn mul(self, rhs: f64) -> Offset {
        Offset(self.0 * rhs)
    }
}

impl core::ops::Div<f64> for Offset {
    type Output = Offset;
    #[inline]
    fn div(self, rhs: f64) -> Offset {
        Offset(self.0 / rhs)
    }
}

impl core::ops::AddAssign for Offset {
    #[inline]
    fn add_assign(&mut self, rhs: Offset) {
        self.0 += rhs.0;
    }
}

impl core::ops::SubAssign for Offset {
    #[inline]
    fn sub_assign(&mut self, rhs: Offset) {
        self.0 -= rhs.0;
    }
}
