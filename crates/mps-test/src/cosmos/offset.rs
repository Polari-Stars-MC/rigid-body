//! `mps_cosmos::offset` 测试 —— P0「相对量才是物理量」的守门。
//!
//! 三组断言，各自钉一件事：
//!
//! 1. **零成本**：`Position` / `Offset` 与 `Vector` 同尺寸、同对齐
//!    （`#[repr(transparent)]`），所以这次重构不改任何数值与内存布局。
//! 2. **逐位一致**：`Offset::between(a, b)` 与裸 `a - b` 的位模式完全相同；
//!    整个世界的平移（模拟浮动原点重定心）不改变力律输出。
//! 3. **类型边界**：`mps_cosmos::gravity` 的每个加速度入口只接收
//!    `Offset`（纯力律）或 `Position`（逐源求和的 n-body），且不接收
//!    `Vector`；`celestial_acceleration` 的函数体里不得再出现
//!    `source.position`（隐式减法）。
//!
//! 对应 [ADR-0048](../../../../docs/adr/0048-relative-quantities-in-force-laws.md) P0。

#[cfg(test)]
mod tests {
    use mps_cosmos::gravity::{
        CelestialSource, NBodySource, celestial_acceleration, n_body_acceleration,
    };
    use mps_cosmos::offset::{Offset, Position};
    use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};
    use rapier3d::prelude::{RigidBodyHandle, Rotation, Vector};
    use std::fs;
    use std::path::PathBuf;

    // ---------------------------------------------------------------- 零成本

    /// 两个包装类型必须是 `Vector` 的透明视图：尺寸/对齐一致，P0 才可能
    /// 「不改数值、不改布局」。
    #[test]
    fn wrappers_are_layout_transparent() {
        assert_eq!(
            core::mem::size_of::<Position>(),
            core::mem::size_of::<Vector>(),
            "Position 必须是 Vector 的透明包装"
        );
        assert_eq!(
            core::mem::align_of::<Position>(),
            core::mem::align_of::<Vector>()
        );
        assert_eq!(
            core::mem::size_of::<Offset>(),
            core::mem::size_of::<Vector>()
        );
        assert_eq!(
            core::mem::align_of::<Offset>(),
            core::mem::align_of::<Vector>()
        );
    }

    // ------------------------------------------------------------ 逐位一致

    /// `Offset::between(a, b)` 必须逐位等于 `a - b`（构造顺序、舍入都不变）。
    #[test]
    fn offset_between_is_bit_identical_to_raw_subtraction() {
        let samples = [
            (1.0, 2.0, 3.0, 0.5, -1.5, 7.25),
            (7.0e6, -3.1e6, 1.0e-3, 1.0e6, 4.0e6, 2.0e-3),
            // 2^40 m 平移后的同日心坐标（浮点可精确表示，差值应逐位还原）。
            (
                1.099_511_627_776e12 + 7.0e6,
                1.0,
                -1.0,
                1.099_511_627_776e12,
                2.0,
                3.0,
            ),
        ];
        for &(ax, ay, az, bx, by, bz) in &samples {
            let a = Position::new(ax, ay, az);
            let b = Position::new(bx, by, bz);
            let d = Offset::between(a, b).to_vector();
            let raw = a.to_vector() - b.to_vector();
            assert_eq!(d.x.to_bits(), raw.x.to_bits(), "x 位不一致");
            assert_eq!(d.y.to_bits(), raw.y.to_bits(), "y 位不一致");
            assert_eq!(d.z.to_bits(), raw.z.to_bits(), "z 位不一致");
        }
    }

    /// 位移的算术（加法、取反、标量乘除）与裸 `Vector` 运算逐位一致。
    #[test]
    fn offset_arithmetic_is_bit_identical_to_vector_arithmetic() {
        let a = Offset::new(1.0e6, -2.0e6, 3.0e-3);
        let b = Offset::new(4.0e5, 2.5e6, -1.0e-3);
        let va = a.to_vector();
        let vb = b.to_vector();

        let sum = (a + b).to_vector();
        assert_eq!(sum.x.to_bits(), (va + vb).x.to_bits());
        assert_eq!(sum.y.to_bits(), (va + vb).y.to_bits());
        assert_eq!(sum.z.to_bits(), (va + vb).z.to_bits());

        let neg = (-a).to_vector();
        assert_eq!(neg.x.to_bits(), (-va).x.to_bits());

        let scaled = (a * 3.0).to_vector();
        assert_eq!(scaled.y.to_bits(), (va * 3.0).y.to_bits());

        let divided = (a / 7.0).to_vector();
        assert_eq!(divided.z.to_bits(), (va / 7.0).z.to_bits());
    }

    /// 坐标 round-trip 不得损失任何位（边界转换是 `self.0` / `Self(v)`）。
    #[test]
    fn position_roundtrip_preserves_bits() {
        let v = Vector::new(1.099_511_627_776e12, -3.3e-9, 7.25);
        let back = Position::from_vector(v).to_vector();
        assert_eq!(back.x.to_bits(), v.x.to_bits());
        assert_eq!(back.y.to_bits(), v.y.to_bits());
        assert_eq!(back.z.to_bits(), v.z.to_bits());
    }

    /// 位移方向约定：`probe.separation_from(source)` = probe - source。
    #[test]
    fn separation_points_from_source_to_probe() {
        let probe = Position::new(3.0, 0.0, 0.0);
        let source = Position::new(1.0, 0.0, 0.0);
        let d = probe.separation_from(source);
        assert_eq!(d.xyz(), (2.0, 0.0, 0.0));
        assert_eq!(probe.distance_to(source), 2.0);
        // 反向即取负。
        assert_eq!((-d).xyz(), (-2.0, 0.0, 0.0));
    }

    /// 核心行为断言：**整个世界平移后，力律输出逐位不变**。
    ///
    /// 这是浮动原点（`CosmosWorld::recenter`）成立的前提。平移量取 `2^40 m`
    /// （约 1.1e12 m，1 AU 的 7 倍）：`7e6 + 2^40` 在 f64 里仍可精确表示，
    /// 故减法能逐位还原原始位移——这才让「逐位」这个词有意义。
    #[test]
    fn gravity_is_bit_identical_under_world_translation() {
        let earth = get_celestial_body(CelestialBodyId::Earth);
        let mut source = CelestialSource::new(earth, earth.max_degree);
        let local = Vector::new(7.0e6, 1.3e6, -2.1e6);

        source.position = Vector::ZERO;
        let a0 = celestial_acceleration(source.offset_to(Position::from_vector(local)), &source);

        let shift = 2f64.powi(40);
        source.position = Vector::new(shift, -shift, 0.5 * shift);
        let probe = Position::from_vector(local + Vector::new(shift, -shift, 0.5 * shift));
        let a1 = celestial_acceleration(source.offset_to(probe), &source);

        assert_eq!(a0.x.to_bits(), a1.x.to_bits(), "平移后 x 分量变了");
        assert_eq!(a0.y.to_bits(), a1.y.to_bits(), "平移后 y 分量变了");
        assert_eq!(a0.z.to_bits(), a1.z.to_bits(), "平移后 z 分量变了");
    }

    /// n-body 逐源求和同样在平移下逐位不变（含不规则质量分布的近场分支）。
    #[test]
    fn n_body_gravity_is_bit_identical_under_world_translation() {
        let self_h = RigidBodyHandle::from_raw_parts(u32::MAX, u32::MAX);
        let src_h = RigidBodyHandle::from_raw_parts(3, 0);
        let sources = vec![NBodySource::monopole(src_h, 3.986_004_4e14)];

        let probe = Vector::new(7.0e6, 0.0, 0.0);
        let src = Vector::new(0.0, 0.0, 0.0);
        let a0 = n_body_acceleration(
            Position::from_vector(probe),
            &sources,
            self_h,
            |_| Position::from_vector(src),
            |_| Rotation::IDENTITY,
            0.0,
        );

        let shift = Vector::new(2f64.powi(40), 0.0, 0.0);
        let a1 = n_body_acceleration(
            Position::from_vector(probe + shift),
            &sources,
            self_h,
            |_| Position::from_vector(src + shift),
            |_| Rotation::IDENTITY,
            0.0,
        );

        assert_eq!(a0.x.to_bits(), a1.x.to_bits());
        assert_eq!(a0.y.to_bits(), a1.y.to_bits());
        assert_eq!(a0.z.to_bits(), a1.z.to_bits());
    }

    // ------------------------------------------------------------ 类型边界

    /// 源文件定位：`crates/mps-cosmos/src/<file>`。
    fn cosmos_src(file: &str) -> PathBuf {
        let manifest = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        manifest
            .parent()
            .expect("crates/ parent")
            .join("mps-cosmos/src")
            .join(file)
    }

    /// 抽出 `pub fn` 的 `(名字, 签名)`——签名从 `pub fn` 扫到第一个 `{`。
    fn pub_fn_signatures(src: &str) -> Vec<(String, String)> {
        let mut out = Vec::new();
        let mut rest = src;
        while let Some(pos) = rest.find("pub fn ") {
            rest = &rest[pos + "pub fn ".len()..];
            let name: String = rest
                .chars()
                .take_while(|c| c.is_alphanumeric() || *c == '_')
                .collect();
            let end = rest.find('{').unwrap_or(rest.len());
            out.push((name, rest[..end].to_string()));
            rest = &rest[end..];
        }
        out
    }

    /// 签名里的**参数表**（括号配平，不含返回类型）。
    ///
    /// 只看参数表：`-> Vector` 是合法的（加速度本来就是向量），要拒绝的是
    /// 「参数里出现裸 `Vector`」。
    fn params_of(sig: &str) -> &str {
        let Some(open) = sig.find('(') else {
            return "";
        };
        let mut depth = 0usize;
        for (i, ch) in sig[open..].char_indices() {
            match ch {
                '(' => depth += 1,
                ')' => {
                    depth -= 1;
                    if depth == 0 {
                        return &sig[open..open + i + 1];
                    }
                }
                _ => {}
            }
        }
        &sig[open..]
    }

    /// 抽出 `pub fn <name>` 的函数体（花括号配平）。
    fn fn_body(src: &str, name: &str) -> Option<String> {
        let start = src.find(&format!("pub fn {name}"))?;
        let after = &src[start..];
        let open = after.find('{')?;
        let bytes: Vec<char> = after[open..].chars().collect();
        let mut depth = 0usize;
        let mut body = String::new();
        for ch in bytes {
            body.push(ch);
            match ch {
                '{' => depth += 1,
                '}' => {
                    depth -= 1;
                    if depth == 0 {
                        return Some(body);
                    }
                }
                _ => {}
            }
        }
        None
    }

    /// **力律不接收绝对坐标。**
    ///
    /// 逐条钉住 `gravity.rs` 的五个加速度入口：纯力律取 `Offset`，逐源求和的
    /// n-body 取 `Position`；任何一条签名里出现裸 `Vector` 都算退化。新增
    /// 加速度入口时这条扫描会自动把它算进去（名字含 `acceleration`），
    /// 所以不存在「忘了加进白名单」的漏网。
    #[test]
    fn no_absolute_position_in_force_laws() {
        let path = cosmos_src("gravity.rs");
        let src = fs::read_to_string(&path).expect("gravity.rs 必须可读");

        // 纯力律：只接收位移。
        for name in [
            "point_mass_acceleration",
            "point_mass_acceleration_softened",
            "point_mass_acceleration_with_softening",
            "celestial_acceleration",
        ] {
            let sig = pub_fn_signatures(&src)
                .into_iter()
                .find(|(n, _)| n == name)
                .map(|(_, s)| s)
                .unwrap_or_else(|| panic!("{name} 不存在——入口被改名了？"));
            assert!(
                sig.contains("Offset"),
                "{name} 的第一位矢参数必须是 Offset（ADR-0048 P0），实际签名：{sig}"
            );
            assert!(
                !params_of(&sig).contains("Vector"),
                "{name} 不得再接收裸 Vector（绝对坐标），实际签名：{sig}"
            );
        }

        // n-body 逐源求和：需要坐标来形成每个源的位移，但只允许 Position。
        let sig = pub_fn_signatures(&src)
            .into_iter()
            .find(|(n, _)| n == "n_body_acceleration")
            .map(|(_, s)| s)
            .expect("n_body_acceleration 不存在——入口被改名了？");
        assert!(
            sig.contains("probe: Position"),
            "n_body_acceleration 的探针必须是 Position，实际签名：{sig}"
        );
        assert!(
            !params_of(&sig).contains("Vector"),
            "n_body_acceleration 不得接收裸 Vector，实际签名：{sig}"
        );

        // 隐式减法必须不存在：相对位移由调用方显式形成。
        let body = fn_body(&src, "celestial_acceleration").expect("函数体不配对");
        assert!(
            !body.contains("source.position"),
            "celestial_acceleration 函数体内不得再出现 source.position——\
             相对位移必须由调用方的 offset_to 形成（ADR-0048 P0）"
        );

        // 兜底：新增的 *acceleration* 入口也不能接收裸 Vector。
        for (name, sig) in pub_fn_signatures(&src) {
            if !name.contains("acceleration") {
                continue;
            }
            assert!(
                !params_of(&sig).contains("Vector"),
                "加速度入口 {name} 接收了裸 Vector：{sig}\n\
                 坐标请用 Position，位移请用 Offset（ADR-0048 P0）"
            );
        }
    }

    /// 位移类型不得提供「坐标 → 位移」的隐式转换。
    ///
    /// `impl From<Vector> for Offset` / `From<Position> for Offset` 任意一条
    /// 出现，就等于把 P0 的类型约束重新打开一个洞：调用方又能把坐标静默当
    /// 位移传给力律。位移必须显式来自 `Offset::between` 或
    /// `Offset::from_vector`（后者是文档写明、可 grep 的边界转换）。
    #[test]
    fn offset_has_no_implicit_coordinate_conversions() {
        let src = fs::read_to_string(cosmos_src("offset.rs")).expect("offset.rs 必须可读");
        for forbidden in [
            "impl From<Vector> for Offset",
            "impl From<Position> for Offset",
            "impl From<Vector> for Position",
        ] {
            assert!(
                !src.contains(forbidden),
                "offset.rs 出现了隐式转换 `{forbidden}`——这会绕过 ADR-0048 P0 的类型约束"
            );
        }
    }
}
