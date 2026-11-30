//! 宇宙域的 **BigInt 均匀格点**（[ADR-0056]）。
//!
//! [ADR-0055] 给星系内部分了「星域」，索引是 `i128`（`1.7e38` 封顶）。那一层够用，
//! 因为星系本身的半径只有 `1e21 m` 量级。但**宇宙域**是第一层，它的数量级由
//! 「宇宙有多远」决定——而宇宙理论上**无限**，`i128` 的 `1.7e38` 只是「很大的
//! 一个数」，不是「没有上界」。
//!
//! 所以这一级用 [`num_bigint::BigInt`]：索引是**任意精度整数**，`+1` 永不溢出，
//! 第 `10^40` 号宇宙域和第 `3` 号是同一类对象。
//!
//! # 「类型无限」与「编码定长」是两件事
//!
//! `BigInt` 在 Rust 里无界，但**任何跨语言/共享内存的表示都必须定长**——arena
//! 槽位、JNI `byte[]`、C ABI 缓冲都是定长字节串。所以本模块把两件事分开：
//!
//! | | 是什么 | 上界 |
//! | --- | --- | --- |
//! | **类型** | [`DomainIndex`] 的三个分量 | 无（`BigInt`） |
//! | **编码** | [`DomainIndex::to_bytes`] 的 96 字节 | `±2^255`（256 位补码） |
//!
//! 超宽的索引**被拒绝**（[`crate::frames::FrameError::DomainIndexOutOfRange`]），
//! 不静默截断。截断会把「第 `2^300` 号域」悄悄变成「第 `0` 号域」——两个相距
//! `1e100 m` 的空间叠在一起，而这种错误在数值上看不出任何异常。
//!
//! # 256 位够不够「理论无限」
//!
//! 默认边长 `2^80 m ≈ 1.21e24 m`（约 `1.28e8 ly`，超星系团尺度）。于是编码能
//! 覆盖的最大坐标是
//!
//! ```text
//! 2^255 × 2^80 = 2^335 m ≈ 7.0e100 m ≈ 7.4e84 ly
//! ```
//!
//! 可观测宇宙半径约 `4.4e26 m`，相差 **74 个数量级**。要越过它，先要解决的是
//! 「f64 原点算不出来」（`2^335 m` 的 ulp 是 `1e85 m`）而不是索引宽度——所以
//! 256 位是当前精度下的合理上限，不是随手取的数。真要更宽，换的是编码宽度常量，
//! 不是索引类型。
//!
//! # 精确性：这一级**故意**不追求逐位精确
//!
//! 星域（[ADR-0055]）能保证「原点精确可表示、相邻换算逐位精确」，因为它把索引
//! 限制在 `2^52` 内。宇宙域**做不到**：`index as f64` 在 `2^52` 之后就开始丢位。
//!
//! 这不是缺陷，是分层的目的——**域只是一个粗锚点**。域内的一切（恒星、行星、
//! 卫星）都在下面的层级里用小量表达，精度由那些层提供。跨域换算的误差是
//! `ulp(域原点)`，而两个相距 `1e24 m` 的域之间引力是 `1e-40` 量级，本来就没有
//! 可算的东西。
//!
//! [ADR-0055]: ../../../docs/adr/0055-sector-lattice.md
//! [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md

use crate::offset::{Offset, Position};
use num_bigint::BigInt;
use num_traits::{FromPrimitive, ToPrimitive};

/// 每个索引分量在 FFI / JNI / arena 里占的字节数（32 = 256 位补码）。
pub const DOMAIN_COMPONENT_BYTES: usize = 32;

/// 一个完整域索引（3 个分量）的字节数。
pub const DOMAIN_INDEX_BYTES: usize = 3 * DOMAIN_COMPONENT_BYTES;

/// 编码能表示的有符号位宽（`±2^255`，补码占 256 位）。
pub const DOMAIN_INDEX_BITS: u32 = 255;

/// 默认宇宙域边长指数：`edge = 2^80 m ≈ 1.21e24 m`（约 `1.28e8 ly`）。
///
/// 取「超星系团」量级：域是比星系（`1e21 m`）粗三级的锚点，域内再按星系 →
/// 星域 → …逐级细分。必须是 2 的幂，理由与星域相同（见 [ADR-0055]）。
///
/// [ADR-0055]: ../../../docs/adr/0055-sector-lattice.md
pub const DEFAULT_DOMAIN_EDGE_EXP: u32 = 80;

/// 一个宇宙域的**整数格点坐标**（任意精度）。
#[derive(Clone, Debug, PartialEq, Eq, Hash, Default)]
pub struct DomainIndex {
    /// x 格点。
    pub x: BigInt,
    /// y 格点。
    pub y: BigInt,
    /// z 格点。
    pub z: BigInt,
}

impl DomainIndex {
    /// 构造一个格点索引（宽度检查留给 [`Self::to_bytes`] / 建图）。
    pub fn new(x: impl Into<BigInt>, y: impl Into<BigInt>, z: impl Into<BigInt>) -> Self {
        Self {
            x: x.into(),
            y: y.into(),
            z: z.into(),
        }
    }

    /// 原点那个域。
    pub fn origin() -> Self {
        Self::default()
    }

    /// 三个分量元组。
    pub fn xyz(&self) -> (&BigInt, &BigInt, &BigInt) {
        (&self.x, &self.y, &self.z)
    }

    /// 是否在 256 位补码的表示范围内（`-2^255 <= v < 2^255`）。
    ///
    /// 注意这与 `BigInt` 的类型范围无关：类型无界，编码有界。见模块文档。
    pub fn is_representable(&self) -> bool {
        fn fits(v: &BigInt) -> bool {
            // `v.bits()` 是**幅值**位宽。要求幅值 < 2^255，且负号侧再留一位，
            // 于是补码能落在 256 位内。
            if v.bits() > DOMAIN_INDEX_BITS as u64 {
                return false;
            }
            if v.bits() == DOMAIN_INDEX_BITS as u64 && v.sign() == num_bigint::Sign::Minus {
                return false;
            }
            true
        }
        fits(&self.x) && fits(&self.y) && fits(&self.z)
    }

    /// 编成 96 字节：每分量 32 字节**大端二进制补码**。超宽返回 `None`。
    ///
    /// 与 Java `new BigInteger(byte[])` 逐字节兼容——两端不需要任何额外约定。
    pub fn to_bytes(&self) -> Option<[u8; DOMAIN_INDEX_BYTES]> {
        if !self.is_representable() {
            return None;
        }
        let mut out = [0u8; DOMAIN_INDEX_BYTES];
        for (i, v) in [&self.x, &self.y, &self.z].into_iter().enumerate() {
            let raw = v.to_signed_bytes_be();
            let dst = &mut out[i * DOMAIN_COMPONENT_BYTES..(i + 1) * DOMAIN_COMPONENT_BYTES];
            // 符号扩展填充：负数补 0xFF，非负补 0x00。
            let fill = if v.sign() == num_bigint::Sign::Minus {
                0xFFu8
            } else {
                0x00u8
            };
            dst.fill(fill);
            // 右对齐贴到尾部（大端：低位在末尾）。
            let n = raw.len().min(DOMAIN_COMPONENT_BYTES);
            dst[DOMAIN_COMPONENT_BYTES - n..].copy_from_slice(&raw[raw.len() - n..]);
        }
        Some(out)
    }

    /// 从 96 字节大端补码解回索引（[`Self::to_bytes`] 的逆）。
    pub fn from_bytes(bytes: &[u8; DOMAIN_INDEX_BYTES]) -> Self {
        let part = |i: usize| {
            let s = &bytes[i * DOMAIN_COMPONENT_BYTES..(i + 1) * DOMAIN_COMPONENT_BYTES];
            BigInt::from_signed_bytes_be(s)
        };
        Self {
            x: part(0),
            y: part(1),
            z: part(2),
        }
    }
}

/// 一个域的**已编码**记录：索引 + 边长指数 + 预编码的 96 字节。
///
/// # 为什么把编码缓存进帧
///
/// arena 每步要把**每个刚体**的所属域写进自己的槽（[ADR-0056]）。如果那时才
/// `BigInt::to_signed_bytes_be()`，就是「每体每步一次堆分配」——域本身几乎不变
/// （这正是域粒度的理由），却要为它付出热路径的分配代价。
///
/// 所以编码在**建帧时**做一次，之后热路径只是 96 字节 `memcpy`。索引与编码存在
/// 同一个结构里，也让「编码和索引不同步」这种错误无法表达。
///
/// [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DomainEntry {
    index: DomainIndex,
    edge_exp: u32,
    encoded: [u8; DOMAIN_INDEX_BYTES],
}

impl DomainEntry {
    /// 编码一次。`None` = 索引超 256 位（原点/编码都无法表示）。
    pub fn new(index: DomainIndex, edge_exp: u32) -> Option<Self> {
        if edge_exp > crate::sector::MAX_EDGE_EXP {
            return None;
        }
        let encoded = index.to_bytes()?;
        Some(Self {
            index,
            edge_exp,
            encoded,
        })
    }

    /// 格点索引。
    #[inline]
    pub fn index(&self) -> &DomainIndex {
        &self.index
    }

    /// 边长指数。
    #[inline]
    pub fn edge_exp(&self) -> u32 {
        self.edge_exp
    }

    /// 预编码的 96 字节（大端补码）。arena 热路径直接拷这 96 字节。
    #[inline]
    pub fn encoded(&self) -> &[u8; DOMAIN_INDEX_BYTES] {
        &self.encoded
    }
}

/// **均匀**宇宙域格：所有域边长都是同一个 `2^edge_exp`。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DomainLattice {
    edge_exp: u32,
}

impl DomainLattice {
    /// 用默认边长（`2^80 m`）建格。
    pub const fn default_domain() -> Self {
        Self {
            edge_exp: DEFAULT_DOMAIN_EDGE_EXP,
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

    /// 域边长（米）。2 的幂在 f64 里没有舍入。
    #[inline]
    pub fn edge(self) -> f64 {
        f64::from_bits((1023 + self.edge_exp as u64) << 52)
    }

    /// 一个**世界坐标**点落在哪个域。
    ///
    /// `None` = 坐标非有限。**不检查索引宽度**：调用方决定要不要建这个域，宽度
    /// 检查在 [`DomainIndex::to_bytes`] / 建图时做——查询一个「超宽域号」是合法
    /// 的（它只是还没被建出来），但把它编码成 96 字节不行。
    ///
    /// 注意：`x / edge` 在 2 的幂除法下无舍入，但 `f64 → BigInt` 只保留 f64 已有
    /// 的有效位。`2^53` 之后 `floor` 结果会落在 f64 的格子上而不是精确整数——这
    /// 是本级「粗锚点」定位的必然结果，见模块文档。
    pub fn index_of(self, world: Position) -> Option<DomainIndex> {
        let edge = self.edge();
        let axis = |v: f64| -> Option<BigInt> {
            if !v.is_finite() {
                return None;
            }
            let q = (v / edge).floor();
            if !q.is_finite() {
                return None;
            }
            BigInt::from_f64(q)
        };
        let (x, y, z) = world.xyz();
        Some(DomainIndex::new(axis(x)?, axis(y)?, axis(z)?))
    }

    /// 一个域的原点在**世界坐标**里的位移。`None` = 索引超宽或换算溢出。
    ///
    /// **近似**：`BigInt → f64` 在超过 `2^53` 后会丢位，`× 2^k` 是精确缩放但输入
    /// 已经不精确。这是本级的定位（粗锚点），精度由内层提供——见模块文档。
    pub fn origin_of(self, index: &DomainIndex) -> Option<Offset> {
        if !index.is_representable() {
            return None;
        }
        let edge = self.edge();
        let axis = |v: &BigInt| -> Option<f64> {
            let f = v.to_f64()?;
            let scaled = f * edge;
            scaled.is_finite().then_some(scaled)
        };
        Some(Offset::new(
            axis(&index.x)?,
            axis(&index.y)?,
            axis(&index.z)?,
        ))
    }

    /// 世界坐标点在某个域里的**局部坐标** = `world − origin(index)`。
    pub fn local_of(self, world: Position, index: &DomainIndex) -> Option<Position> {
        let origin = self.origin_of(index)?;
        Some(world - origin)
    }

    /// 把某域里的局部坐标升到世界坐标 = `origin(index) + local`。
    pub fn to_world(self, local: Position, index: &DomainIndex) -> Option<Position> {
        let origin = self.origin_of(index)?;
        Some(local + origin)
    }
}

impl Default for DomainLattice {
    fn default() -> Self {
        Self::default_domain()
    }
}

/// 编码宽度是 ABI 可见的数：改了就要新 ADR。
const _: () = {
    assert!(DOMAIN_COMPONENT_BYTES == 32);
    assert!(DOMAIN_INDEX_BYTES == 96);
    assert!(DOMAIN_INDEX_BITS == 255);
    assert!(DEFAULT_DOMAIN_EDGE_EXP == 80);
};
