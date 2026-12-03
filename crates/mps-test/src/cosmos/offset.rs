//! `mps_cosmos::offset` tests -- the guard for P0, "only relative quantities are physical".
//!
//! Three assertion groups, each pinning one thing:
//!
//! 1. **Zero cost**: `Position` / `Offset` have the same size and alignment as `Vector`
//!    (`#[repr(transparent)]`), so this refactor changes no numeric result and no memory layout.
//! 2. **Bit-identical**: the bit pattern of `Offset::between(a, b)` is exactly that of a bare `a - b`;
//!    translating the whole world (simulating a floating-origin recentre) changes no force-law output.
//! 3. **Type boundary**: every acceleration entry point of `mps_cosmos::gravity` accepts only
//!    `Offset` (pure force law) or `Position` (per-source n-body sum) and never
//!    `Vector`; and the body of `celestial_acceleration` must no longer contain
//!    `source.position` (an implicit subtraction).
//!
//! Relates to P0.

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

    // ---------------------------------------------------------------- Zero cost

    /// Both wrapper types must be transparent views of `Vector` (same size/alignment), which is what makes P0
    /// "no numeric change, no layout change" possible.
    #[test]
    fn wrappers_are_layout_transparent() {
        assert_eq!(
            core::mem::size_of::<Position>(),
            core::mem::size_of::<Vector>(),
            "Position must be a transparent wrapper around Vector"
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

    // ------------------------------------------------------------ Bit-identical

    /// `Offset::between(a, b)` must be bit-identical to `a - b` (same construction order, same rounding).
    #[test]
    fn offset_between_is_bit_identical_to_raw_subtraction() {
        let samples = [
            (1.0, 2.0, 3.0, 0.5, -1.5, 7.25),
            (7.0e6, -3.1e6, 1.0e-3, 1.0e6, 4.0e6, 2.0e-3),
            // The same heliocentric coordinate after a 2^40 m translation (exactly representable in floating point, so the difference must come back bit for bit).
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
            assert_eq!(d.x.to_bits(), raw.x.to_bits(), "x bits differ");
            assert_eq!(d.y.to_bits(), raw.y.to_bits(), "y bits differ");
            assert_eq!(d.z.to_bits(), raw.z.to_bits(), "z bits differ");
        }
    }

    /// Offset arithmetic (add, negate, scalar multiply/divide) is bit-identical to the bare `Vector` operations.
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

    /// A coordinate round trip must not lose a single bit (the boundary conversion is `self.0` / `Self(v)`).
    #[test]
    fn position_roundtrip_preserves_bits() {
        let v = Vector::new(1.099_511_627_776e12, -3.3e-9, 7.25);
        let back = Position::from_vector(v).to_vector();
        assert_eq!(back.x.to_bits(), v.x.to_bits());
        assert_eq!(back.y.to_bits(), v.y.to_bits());
        assert_eq!(back.z.to_bits(), v.z.to_bits());
    }

    /// Offset direction convention: `probe.separation_from(source)` = probe - source.
    #[test]
    fn separation_points_from_source_to_probe() {
        let probe = Position::new(3.0, 0.0, 0.0);
        let source = Position::new(1.0, 0.0, 0.0);
        let d = probe.separation_from(source);
        assert_eq!(d.xyz(), (2.0, 0.0, 0.0));
        assert_eq!(probe.distance_to(source), 2.0);
        // The reverse is the negation.
        assert_eq!((-d).xyz(), (-2.0, 0.0, 0.0));
    }

    /// The core behavioural assertion: **after translating the whole world, the force-law output is bit-identical**.
    ///
    /// That is the premise behind the floating origin (`CosmosWorld::recenter`). The translation is `2^40 m`
    /// (~1.1e12 m, seven times 1 AU): `7e6 + 2^40` is still exactly representable in f64,
    /// so the subtraction recovers the original offset bit for bit -- which is what makes the word "bit-identical" meaningful.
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

        assert_eq!(
            a0.x.to_bits(),
            a1.x.to_bits(),
            "the x component changed after the translation"
        );
        assert_eq!(
            a0.y.to_bits(),
            a1.y.to_bits(),
            "the y component changed after the translation"
        );
        assert_eq!(
            a0.z.to_bits(),
            a1.z.to_bits(),
            "the z component changed after the translation"
        );
    }

    /// The per-source n-body sum is bit-identical under translation too (including the near-field branch for an irregular mass distribution).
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

    // ------------------------------------------------------------ Type boundary

    /// Source-file locator: `crates/mps-cosmos/src/<file>`.
    fn cosmos_src(file: &str) -> PathBuf {
        let manifest = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        manifest
            .parent()
            .expect("crates/ parent")
            .join("mps-cosmos/src")
            .join(file)
    }

    /// Extract the `(name, signature)` of every `pub fn` -- the signature runs from `pub fn` to the first `{`.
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

    /// The **parameter list** inside a signature (parenthesis-balanced, return type excluded).
    ///
    /// Only the parameter list is inspected: `-> Vector` is legal (an acceleration is a vector); what must be rejected is
    /// a bare `Vector` appearing among the parameters.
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

    /// Extract the body of `pub fn <name>` (brace-balanced).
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

    /// **A force law must not accept absolute coordinates.**
    ///
    /// It pins the five acceleration entry points of `gravity.rs` one by one: pure force laws take `Offset`, the per-source
    /// n-body sum takes `Position`; any bare `Vector` in a signature counts as a regression. When a new
    /// acceleration entry point is added, this scan picks it up automatically (the name contains `acceleration`),
    /// so there is no way to slip one past by forgetting the whitelist.
    #[test]
    fn no_absolute_position_in_force_laws() {
        let path = cosmos_src("gravity.rs");
        let src = fs::read_to_string(&path).expect("gravity.rs must be readable");

        // Pure force law: it takes only an offset.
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
                .unwrap_or_else(|| panic!("{name} does not exist -- was the entry point renamed?"));
            assert!(
                sig.contains("Offset"),
                "{name}'s first position argument must be an Offset (P0), actual signature: {sig}"
            );
            assert!(
                !params_of(&sig).contains("Vector"),
                "{name} must not accept a bare Vector (absolute coordinate) any more, actual signature: {sig}"
            );
        }

        // The per-source n-body sum: it needs coordinates to form each source's offset, but only `Position` is allowed.
        let sig = pub_fn_signatures(&src)
            .into_iter()
            .find(|(n, _)| n == "n_body_acceleration")
            .map(|(_, s)| s)
            .expect("n_body_acceleration does not exist -- was the entry point renamed?");
        assert!(
            sig.contains("probe: Position"),
            "the probe argument of n_body_acceleration must be a Position, actual signature: {sig}"
        );
        assert!(
            !params_of(&sig).contains("Vector"),
            "n_body_acceleration must not accept a bare Vector, actual signature: {sig}"
        );

        // The implicit subtraction must be gone: the relative offset is formed explicitly by the caller.
        let body = fn_body(&src, "celestial_acceleration").expect("unbalanced function body");
        assert!(
            !body.contains("source.position"),
            "the body of celestial_acceleration must no longer contain source.position -- \
             the relative offset must be formed by the caller's offset_to (P0)"
        );

        // Fallback: a newly added *acceleration* entry point must not accept a bare Vector either.
        for (name, sig) in pub_fn_signatures(&src) {
            if !name.contains("acceleration") {
                continue;
            }
            assert!(
                !params_of(&sig).contains("Vector"),
                "the acceleration entry point {name} accepted a bare Vector: {sig}\n\
                 use Position for coordinates and Offset for offsets (P0)"
            );
        }
    }

    /// The offset type must not offer an implicit "coordinate -> offset" conversion.
    ///
    /// If either `impl From<Vector> for Offset` or `From<Position> for Offset` appears, the type constraint of P0
    /// has a fresh hole: callers could silently pass a coordinate where a force law expects an offset.
    /// An offset must come explicitly from `Offset::between` or
    /// `Offset::from_vector` (the documented, greppable boundary conversion).
    #[test]
    fn offset_has_no_implicit_coordinate_conversions() {
        let src = fs::read_to_string(cosmos_src("offset.rs")).expect("offset.rs must be readable");
        for forbidden in [
            "impl From<Vector> for Offset",
            "impl From<Position> for Offset",
            "impl From<Vector> for Position",
        ] {
            assert!(
                !src.contains(forbidden),
                "offset.rs contains the implicit conversion `{forbidden}` -- that bypasses the type constraint of P0"
            );
        }
    }
}
