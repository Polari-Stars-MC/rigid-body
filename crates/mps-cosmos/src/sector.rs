//! 星域的 **i128 均匀格点**（[ADR-0055]）。
//!
//! 星系内部按「星域」划分时，坐标不能用浮点偏移——那会让「一个点属于哪个星域」
//! 依赖舍入，于是边界附近的天体会在两个星域之间抖动。本模块用 **`i128` 整数索引**
//! 标识星域（索引空间近乎无界，邻域运算永不回绕），格点是**均匀的**（所有星域边长
//! 相同、且是 2 的幂），从而把三件事做成**精确**而不是「误差可忽略」：
//!
//! 1. **归属**：`floor(x / edge)` 里 `x / edge` 是 2 的幂缩放（只动指数、不动尾数），
//!    所以除法精确，`floor` 给出唯一整数——归属没有抖动。
//! 2. **原点**：`index as f64 * edge`。`index` 在 `2^52` 以内时整数→浮点精确，
//!    乘 2 的幂是精确缩放，所以**每个星域原点都是精确可表示的数**。
//! 3. **相邻换算**：相邻星域原点之差**恒等于** `edge`（一个精确的数），所以两次
//!    换算只做一次加减，逐位精确（Sterbenz：同号且比值 ≤2 时减法无舍入）。
//!
//! # 为什么索引是 `i128` 而不是 `i64`
//!
//! `i64` 的 `2^63` 上界在「邻域运算」上不够：`index + 1`、`origin + edge` 这类
//! 操作在边界处会回绕，而回绕是**静默**的（越界星域会变成对侧星域）。`i128` 让
//! 索引空间大到不可能被真实场景触及，于是 **`+1`/`-1` 永不回绕**。
//!
//! 注意区分两件事：
//!
//! - **类型范围**（`i128`，约 `1.7e38`）：索引能表达多大；
//! - **精确半径**（`2^52`，见 [`MAX_SECTOR_INDEX`]）：原点还能被 f64 **精确**表示。
//!
//! 后者是 f64 的性质，不是索引类型的性质。`i128` 不会提升精确半径；越过 `2^52` 的
//! 索引仍然被 [`SectorLattice::origin_of`] 拒绝。
//!
//! # 跨语言表示：16 字节大端补码
//!
//! 索引在 FFI / JNI / arena 里都以 **每分量 16 字节、大端二进制补码**（
//! [`SECTOR_COMPONENT_BYTES`]）出现。这个形状是刻意选的：Java 的
//! `new java.math.BigInteger(byte[])` 正好吃「大端二进制补码」，于是
//!
//! ```text
//! Rust:  i128::to_be_bytes()            → 16 字节
//! Java:  new BigInteger(bytes)          → 同一个整数
//! Java:  v.toByteArray() → 补齐/截断 16  → 同一个整数
//! ```
//!
//! 两端不需要任何协议约定（字节序、符号位都跟标准库一致）。唯一要做的是 Java 侧
//! 把 `BigInteger.toByteArray()` 的**最小长度**（可能是 17 字节，也可能是 1 字节）
//! 补齐/截断到 16——见 `crates/mps-test/java/.../MPSNative.java` 的 `toFixed16`。
//!
//! # 为什么必须均匀
//!
//! 自适应细分（八叉树）能让稀疏区更省，但它让「星域边长」变成每个节点的属性，
//! 于是：相邻星域的换算要逐级查表、`edge` 不再是常数、录制要存整棵树才能重演。
//! 均匀格点把这些全部消掉：**一张常数表 + 一个整数索引**就够了。代价是空星域
//! 也占索引空间——而索引是 `i128`，空间不要钱。
//!
//! # 数量级
//!
//! 默认边长 `2^53 m ≈ 0.95 ly`：一个 `1e21 m` 量级的星系半径约 `1e5` 个星域，
//! 索引远在 `2^52` 之内，原点精确。若需要更细的划分，换更小的 `edge_exp`；
//! 但**不要**用非 2 的幂——那会立刻失去上面三条精确性。
//!
//! [ADR-0055]: ../../../docs/adr/0055-sector-lattice.md

use crate::offset::{Offset, Position};

/// 星域索引的绝对值上限（含 `2^52`）：`2^53` 是 f64 能精确表示的整数边界，
/// 留一位余量后 `index as f64` 与 `index as f64 * 2^k` 都精确。
///
/// **这是精确半径，不是类型上界**（类型是 `i128`）。见模块文档。
pub const MAX_SECTOR_INDEX: i128 = 1 << 52;

/// **边长指数的上界**（edge = 2^exp，exp <= 1023）。
///
/// 1023 是 f64 指数的最大值：再多一位 2^k 就变 inf，格点运算全成 NaN。
///
/// 此前这个数字在 8 处硬编码（sector.rs / domain.rs / edit.rs / ffi.rs /
/// frame_replay.rs），任何一处改动都会让「哪些指数合法」出现两个答案。现在
/// 它们是同一个常量。
pub const MAX_EDGE_EXP: u32 = 1023;

/// 默认星域边长指数：`edge = 2^53 m ≈ 0.95 ly`。
///
/// 取 1 光年量级是因为星域是**星系内**的划分：再细就该用恒星帧（`1e17 m` 尺度），
/// 再粗就退化成星系本身。`2^53` 而不是 `1e16` 是因为必须是 2 的幂（见模块文档）。
pub const DEFAULT_SECTOR_EDGE_EXP: u32 = 53;

/// 每个索引分量在 FFI / JNI / arena 里占的字节数（16 字节大端补码）。
pub const SECTOR_COMPONENT_BYTES: usize = 16;

/// 一个完整索引（3 个分量）的字节数。
pub const SECTOR_INDEX_BYTES: usize = 3 * SECTOR_COMPONENT_BYTES;

/// 一个星域的**整数格点坐标**（`i128` 体系）。
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct SectorIndex {
    /// x 格点。
    pub x: i128,
    /// y 格点。
    pub y: i128,
    /// z 格点。
    pub z: i128,
}

impl SectorIndex {
    /// 构造一个格点索引（范围检查留给 [`SectorLattice::origin_of`]）。
    #[inline]
    pub const fn new(x: i128, y: i128, z: i128) -> Self {
        Self { x, y, z }
    }

    /// 原点那个星域。
    pub const ORIGIN: Self = Self::new(0, 0, 0);

    /// 是否在**精确可表示**范围内（三个分量都满足 `|v| <=` [`MAX_SECTOR_INDEX`]）。
    ///
    /// 注意这与 `i128` 的类型范围无关：`i128` 能装到 `1.7e38`，但越过 `2^52` 后
    /// 原点就不再精确——所以超出时 [`SectorLattice::origin_of`] 返回 `None`。
    #[inline]
    pub fn is_representable(self) -> bool {
        let over = |v: i128| v.unsigned_abs() > MAX_SECTOR_INDEX.unsigned_abs();
        !(over(self.x) || over(self.y) || over(self.z))
    }

    /// 三个分量元组。
    #[inline]
    pub fn xyz(self) -> (i128, i128, i128) {
        (self.x, self.y, self.z)
    }

    /// 编成 48 字节：每分量 16 字节**大端二进制补码**。
    ///
    /// 与 Java `new BigInteger(byte[])` 逐字节兼容——两端不需要任何额外约定。
    #[inline]
    pub fn to_bytes(self) -> [u8; SECTOR_INDEX_BYTES] {
        let mut out = [0u8; SECTOR_INDEX_BYTES];
        out[0..16].copy_from_slice(&self.x.to_be_bytes());
        out[16..32].copy_from_slice(&self.y.to_be_bytes());
        out[32..48].copy_from_slice(&self.z.to_be_bytes());
        out
    }

    /// 从 48 字节大端补码解回索引（[`Self::to_bytes`] 的逆）。
    #[inline]
    pub fn from_bytes(bytes: &[u8; SECTOR_INDEX_BYTES]) -> Self {
        let mut x = [0u8; 16];
        let mut y = [0u8; 16];
        let mut z = [0u8; 16];
        x.copy_from_slice(&bytes[0..16]);
        y.copy_from_slice(&bytes[16..32]);
        z.copy_from_slice(&bytes[32..48]);
        Self {
            x: i128::from_be_bytes(x),
            y: i128::from_be_bytes(y),
            z: i128::from_be_bytes(z),
        }
    }
}

/// **均匀**星域格：所有星域边长都是同一个 `2^edge_exp`。
///
/// 「均匀」是硬约束而不是实现细节：它让相邻换算恒为一次精确加减（见模块文档）。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SectorLattice {
    edge_exp: u32,
}

impl SectorLattice {
    /// 用默认边长（`2^53 m ≈ 0.95 ly`）建格。
    pub const fn default_ly() -> Self {
        Self {
            edge_exp: DEFAULT_SECTOR_EDGE_EXP,
        }
    }

    /// 用指定指数建格。`edge_exp > crate::sector::MAX_EDGE_EXP` 会让 `2^k` 溢出 f64（`inf`），返回 `None`。
    pub fn new(edge_exp: u32) -> Option<Self> {
        if edge_exp > crate::sector::MAX_EDGE_EXP {
            return None;
        }
        Some(Self { edge_exp })
    }

    /// 边长指数。
    #[inline]
    pub fn edge_exp(self) -> u32 {
        self.edge_exp
    }

    /// 星域边长（米）。**精确**：2 的幂在 f64 里没有舍入。
    #[inline]
    pub fn edge(self) -> f64 {
        // `2^k` 的构造走 `powi` 会让编译器生成可能带舍入的路径；这里用位运算
        // 直接拼指数（偏置 1023，尾数全零），保证结果就是那个 2 的幂。
        f64::from_bits((1023 + self.edge_exp as u64) << 52)
    }

    /// 一个**星系坐标**点落在哪个星域。`None` = 坐标非有限，或索引超出
    /// [`MAX_SECTOR_INDEX`]（该用星系帧直接承载，而不是硬塞进星域）。
    ///
    /// 精确性：`x / edge` 是 2 的幂缩放（只动指数、不动尾数），所以除法无舍入；
    /// `floor` 因此给出唯一整数——**归属不会在边界上抖动**。
    pub fn index_of(self, galaxy_local: Position) -> Option<SectorIndex> {
        let edge = self.edge();
        let (x, y, z) = galaxy_local.xyz();
        let axis = |v: f64| -> Option<i128> {
            if !v.is_finite() {
                return None;
            }
            let q = v / edge;
            if !q.is_finite() || q.abs() > MAX_SECTOR_INDEX as f64 {
                return None;
            }
            Some(q.floor() as i128)
        };
        Some(SectorIndex::new(axis(x)?, axis(y)?, axis(z)?))
    }

    /// 一个星域的原点在**星系坐标**里的位移。`None` = 索引超精确半径。
    ///
    /// 精确性：`index as f64` 在 `2^52` 以内精确，乘 `2^k` 是精确缩放，所以原点
    /// **精确可表示**；相邻星域原点之差恒等于 `edge`。
    pub fn origin_of(self, index: SectorIndex) -> Option<Offset> {
        if !index.is_representable() {
            return None;
        }
        let edge = self.edge();
        Some(Offset::new(
            index.x as f64 * edge,
            index.y as f64 * edge,
            index.z as f64 * edge,
        ))
    }

    /// 星系坐标点在某个星域里的**局部坐标** = `galaxy − origin(index)`。
    ///
    /// 结果落在 `[0, edge)`（每轴），是「本级尺度」上的小量。
    pub fn local_of(self, galaxy_local: Position, index: SectorIndex) -> Option<Position> {
        let origin = self.origin_of(index)?;
        Some(galaxy_local - origin)
    }

    /// 把某星域里的局部坐标升到星系坐标 = `origin(index) + local`。
    pub fn to_galaxy(self, local: Position, index: SectorIndex) -> Option<Position> {
        let origin = self.origin_of(index)?;
        Some(local + origin)
    }
}

impl Default for SectorLattice {
    fn default() -> Self {
        Self::default_ly()
    }
}

/// 编译期钉住边界：`2^52` 必须是 f64 精确表示的最大整数区间内。
const _: () = {
    assert!(MAX_SECTOR_INDEX == 4_503_599_627_370_496);
    assert!(MAX_SECTOR_INDEX < (1i128 << 53));
    assert!(SECTOR_INDEX_BYTES == 48);
};
