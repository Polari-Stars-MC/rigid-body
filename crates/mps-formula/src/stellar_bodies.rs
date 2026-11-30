//! 让**邻近恒星**成为引力源：把星表的物理参数转成 `CelestialBody` 静态表。
//!
//! # 为什么不能直接用 `CelestialBodyId`
//!
//! `CelestialBodyId` 是**封闭枚举**（10 个太阳系天体），被 179 处代码 `match`。
//! 往里加 29 颗恒星会波及每一个 `match`，而绝大多数根本不该认识比邻星。
//!
//! 所以这里另开一张 `&'static CelestialBody` 表 + 按名字的查询入口
//! [`stellar_body`]。`CelestialSource` 只要求 `&'static CelestialBody`，
//! 拿到它就能把恒星当引力源。
//!
//! # GM 怎么算
//!
//! 星表给的是**太阳质量倍数**，而引力需要 `GM`（m³/s²）。换算：
//!
//! ```text
//! GM = mass_solar × SUN_GM
//! ```
//!
//! 用 `SUN_GM` 而不是「质量 × G」：这样**整条换算只有一个常数来源**，不会因为
//! `G` 的取值版本不同而与太阳系内部不自洽——比邻星的引力与太阳的引力必须是
//! 同一把尺子量出来的。
//!
//! # 半径与 J2
//!
//! 半径用 `radius_solar × SUN_EQ_RADIUS`。**J2 一律取 0**：绝大多数恒星的自转
//! 扁率没有被测出来，编一个 J2 会让「恒星扁率」变成一个看起来精确的假数。
//! `0` 表示「按点质量处理」——这是**诚实**的默认值，不是偷懒。
//!
//! # 为什么用 `OnceLock` 而不是 `static` 数组字面量
//!
//! `CelestialBody` 没有 `Copy`（它含 `&'static [f64]`，本可以 `Copy`，但数据层
//! 已经定型），所以 `const fn` 返回数组再逐个赋值编译不过。`OnceLock` 只在首次
//! 查询时构造一次，之后是普通引用——对「引力源表」这种全局只读数据是最合适的形状。

use crate::celestial_data::{CelestialBody, SUN_EQ_RADIUS, SUN_GM};
use crate::galaxy_data::{NEARBY_STARS, StarSystem};
use std::sync::OnceLock;

/// 整张恒星引力源表（首次查询时构造）。
static STELLAR_BODIES: OnceLock<Vec<CelestialBody>> = OnceLock::new();

/// 把一条星表记录转成引力源。
///
/// 公开是为了让调用方能对**不在**星表里的恒星（比如宿主自己的数据）复用同一套
/// 单位换算，而不是各自实现一遍 `mass_solar × SUN_GM`。
pub fn body_from_star(s: &StarSystem) -> CelestialBody {
    let radius = s.radius_solar * SUN_EQ_RADIUS;
    CelestialBody {
        name: s.name,
        // 质量倍数 × 太阳 GM：整条换算只有一个常数来源。
        gm: s.mass_solar * SUN_GM,
        equatorial_radius: radius,
        // 扁率未测量。0 = 按球处理（不是「测出来是 0」）。
        flattening: 0.0,
        rotation_rate: rotation_rate_from_period_days(s.rotation_period_days),
        // J2..J6 全 0：绝大多数恒星的自转扁率没被测出来，编一个会变成假精度。
        j2: 0.0,
        j3: 0.0,
        j4: 0.0,
        j5: 0.0,
        j6: 0.0,
        // 不建球谐：恒星的多极矩需要专门测光数据。
        max_degree: 0,
        c_coeffs: &[],
        s_coeffs: &[],
        ref_radius: radius,
        // 恒星没有「大气标高」这种属性。
        surface_density: 0.0,
        scale_height: 0.0,
        // 恒星不接收自己的辐射压。
        solar_pressure_constant: 0.0,
    }
}

/// 自转周期（日）→ 角速度（rad/s）。非法输入返回 `0`（不是 `NaN`）。
pub fn rotation_rate_from_period_days(period_days: f64) -> f64 {
    // !(x > 0.0) 而不是 x <= 0.0：NaN 两个比较都是 false，用前者才能把
    // 「NaN 周期」也挡下去（后者会让 NaN 穿过去）。clippy 嫌它难读，但这里是
    // **故意的**——换成 partial_cmp 反而要写三行来达到同样的效果。
    #[allow(clippy::neg_cmp_op_on_partial_ord)]
    if !(period_days > 0.0) || !period_days.is_finite() {
        return 0.0;
    }
    std::f64::consts::TAU / (period_days * 86_400.0)
}

fn table() -> &'static Vec<CelestialBody> {
    STELLAR_BODIES.get_or_init(|| NEARBY_STARS.iter().map(body_from_star).collect())
}

/// 按名字取恒星引力源（大小写不敏感）。`None` = 星表里没有。
pub fn stellar_body(name: &str) -> Option<&'static CelestialBody> {
    table().iter().find(|b| b.name.eq_ignore_ascii_case(name))
}

/// 按星表下标取（顺序与 [`NEARBY_STARS`] 一致）。
pub fn stellar_body_at(index: usize) -> Option<&'static CelestialBody> {
    table().get(index)
}

/// 整张表（顺序与 [`NEARBY_STARS`] 一致）。
pub fn stellar_bodies() -> &'static [CelestialBody] {
    table().as_slice()
}

/// 编译期钉住：太阳的 GM 与半径是正的（换算的基准）。
const _: () = {
    assert!(SUN_GM > 0.0);
    assert!(SUN_EQ_RADIUS > 0.0);
};
