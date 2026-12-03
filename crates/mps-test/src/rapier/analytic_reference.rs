//! Analytic-solution comparisons (ROADMAP "still open" item 6 / ).
//!
//! ## Why this layer is necessary
//!
//!  The finiteness sweep can only prove "the output is a finite number".
//!  The conservation laws can only prove "the totals do not drift".
//!
//! Neither catches **a wrong formula**: a function that writes `Tc/Th` instead of `1 − Tc/Th` returns a perfectly finite number
//! and violates no conservation law, yet it is simply wrong.
//!
//! The only thing that catches such defects is an **analytic-solution comparison** - write the expected value from first principles and compare it with the implementation.
//! ~[0033](0033-per-step-exact-integration.md)
//! That batch found 5 real bugs with exactly this method.
//!
//! ## Two principles
//!
//! 1. **Expected values come from physics, not from the implementation.** Write `1 − Tc/Th` first, then run the test. Never read the implementation first
//!    and copy it - that only copies the bug into the assertion.
//! 2. **Prefer identities.** Identities (such as `E² − (pc)² = (mc²)²`, `COP_HP = COP_R + 1`)
//!    do not depend on sign conventions or parameter order, are the least likely to be written wrongly, and validate several functions at once.

#[cfg(test)]
mod tests {
    use mps_formula::plasma::{
        gyrofrequency, larmor_radius, mhd_wave_speeds, mirror_loss_cone_angle, mirror_ratio,
        plasma_beta,
    };
    use mps_formula::relativity::{
        chirp_mass, cosmological_redshift, gravitational_redshift, hubble_recession_velocity,
        photon_sphere_radius, redshift_from_wavelengths, relativistic_doppler_longitudinal,
        relativistic_energy_from_momentum, relativistic_momentum, relativistic_total_energy,
        schwarzschild_isco,
    };
    use mps_formula::thermodynamics::{
        carnot_efficiency, carnot_refrigeration_cop, entropy_change_constant_volume, heat_pump_cop,
        ideal_gas_pressure, ideal_gas_temperature, ideal_gas_volume, otto_efficiency,
        prandtl_number, reynolds_number, van_der_waals_critical_point,
    };

    /// Universal gas constant (J/(mol·K)), 2019 SI definition.
    const R: f64 = 8.314_462_618;
    /// Speed of light in vacuum (m/s), SI definition.
    const C: f64 = 299_792_458.0;
    /// Gravitational constant (m³/(kg·s²)), CODATA 2018.
    const G: f64 = 6.674_30e-11;

    fn rel(a: f64, b: f64) -> f64 {
        let d = (a - b).abs();
        let s = a.abs().max(b.abs());
        if s == 0.0 { d } else { d / s }
    }

    // ── Thermodynamics: analytic values ──────────────────────────────────────────────────────

    /// Carnot efficiency: `η = 1 − Tc/Th`.
    ///
    /// This is the upper bound given by the second law of thermodynamics; no heat engine can exceed it. Numerically it is also the easiest to verify:
    /// just two temperatures.
    #[test]
    fn carnot_efficiency_matches_the_textbook_formula() {
        for (th, tc) in [(500.0, 300.0), (800.0, 300.0), (373.15, 273.15)] {
            let eta = carnot_efficiency(th, tc).unwrap();
            let expect = 1.0 - tc / th;
            assert!(
                rel(eta, expect) < 1e-12,
                "η(Th={th}, Tc={tc}) = {eta}, expected {expect}"
            );
            // Physical bound: 0 <= η < 1.
            assert!((0.0..1.0).contains(&eta));
        }
    }

    /// **Identity**: `COP_refrigeration = (1 − η) / η`.
    ///
    /// This ties together two **independently implemented** functions - the Carnot efficiency and the refrigeration COP are both computed from
    /// `Th` and `Tc`, but through different formula paths. If either is wrong, the identity breaks.
    ///
    /// It does not depend on sign conventions and does not fail if the parameter order is swapped (swapping both sides together is fine).
    #[test]
    fn refrigeration_cop_is_consistent_with_carnot_efficiency() {
        for (th, tc) in [(500.0, 300.0), (300.0, 280.0), (1000.0, 250.0)] {
            let eta = carnot_efficiency(th, tc).unwrap();
            let cop = carnot_refrigeration_cop(tc, th).unwrap();
            let expect = (1.0 - eta) / eta;
            assert!(
                rel(cop, expect) < 1e-12,
                "COP_R(Th={th}, Tc={tc}) = {cop}，(1−η)/η = {expect}"
            );
        }
    }

    /// **Identity**: `COP_heat_pump = COP_refrigeration + 1`.
    ///
    /// Physical origin: a heat pump's payoff is "heat delivered to the hot side", a refrigerator's payoff is "heat removed from the cold side",
    /// and the difference is exactly the work input (normalized to 1).
    #[test]
    fn heat_pump_cop_is_refrigeration_cop_plus_one() {
        for (th, tc) in [(500.0, 300.0), (320.0, 290.0), (900.0, 300.0)] {
            let cop_r = carnot_refrigeration_cop(tc, th).unwrap();
            let cop_hp = heat_pump_cop(tc, th).unwrap();
            assert!(
                (cop_hp - (cop_r + 1.0)).abs() < 1e-12,
                "COP_HP = {cop_hp}，COP_R + 1 = {}",
                cop_r + 1.0
            );
        }
    }

    /// Otto cycle efficiency: `η = 1 − r^(1−γ)`.
    ///
    /// Equivalent form `1 − 1/r^(γ−1)`. Writing `r^(1−γ)` differs from the implementation's form but is mathematically equivalent -
    /// which incidentally verifies the exponent sign is not inverted.
    #[test]
    fn otto_efficiency_matches_the_textbook_formula() {
        for (r, gamma) in [(8.0, 1.4), (10.0, 1.4), (6.0, 1.3)] {
            let eta = otto_efficiency(r, gamma).unwrap();
            let expect = 1.0 - r.powf(1.0 - gamma);
            assert!(
                rel(eta, expect) < 1e-12,
                "η_otto(r={r}, γ={gamma}) = {eta}, expected {expect}"
            );
            // A larger compression ratio gives higher efficiency (same γ).
            let higher = otto_efficiency(r * 1.5, gamma).unwrap();
            assert!(
                higher > eta,
                "a larger compression ratio should raise efficiency: {eta} → {higher}"
            );
        }
    }

    /// Ideal gas law: `P = nRT/V`.
    #[test]
    fn ideal_gas_law_matches_pv_equals_nrt() {
        let (n, t, vol) = (2.0, 300.0, 0.05);
        let p = ideal_gas_pressure(vol, n, t).unwrap();
        let expect = n * R * t / vol;
        assert!(rel(p, expect) < 1e-12, "P = {p}, expected {expect}");
    }

    /// **Identity**: the three steps `P → V → T` must return the original value.
    ///
    /// The three functions are three solutions of one equation and must close when substituted into each other. This catches "one inverse solve is wrong"
    /// - each function's absolute value looks "reasonable" on its own; only the closed loop exposes it.
    #[test]
    fn ideal_gas_solvers_form_a_closed_loop() {
        let (n, t, vol) = (1.5, 350.0, 0.02);
        let p = ideal_gas_pressure(vol, n, t).unwrap();
        let v2 = ideal_gas_volume(p, n, t).unwrap();
        assert!(rel(v2, vol) < 1e-12, "V closed loop: {v2} vs {vol}");

        let t2 = ideal_gas_temperature(p, vol, n).unwrap();
        assert!(rel(t2, t) < 1e-12, "T closed loop: {t2} vs {t}");
    }

    /// Isochoric entropy change: `ΔS = n·Cv·ln(T2/T1)`.
    #[test]
    fn entropy_change_at_constant_volume_matches_the_formula() {
        let (n, cv, t1, t2) = (1.0, 20.8, 300.0, 600.0);
        let ds = entropy_change_constant_volume(n, cv, t1, t2).unwrap();
        let expect = n * cv * (t2 / t1).ln();
        assert!(rel(ds, expect) < 1e-12, "ΔS = {ds}, expected {expect}");
        // The reverse process must cancel it exactly.
        let back = entropy_change_constant_volume(n, cv, t2, t1).unwrap();
        assert!(
            (ds + back).abs() < 1e-12,
            "entropy change must be reversible: {ds} + {back}"
        );
    }

    /// Prandtl number: `Pr = cp·μ/k`.
    #[test]
    fn prandtl_number_matches_the_formula() {
        let (cp, mu, k) = (1005.0, 1.81e-5, 0.026);
        let pr = prandtl_number(cp, mu, k).unwrap();
        let expect = cp * mu / k;
        assert!(rel(pr, expect) < 1e-12, "Pr = {pr}, expected {expect}");
        // Air's Pr should be near 0.7 - a magnitude backstop.
        assert!(
            (0.6..0.8).contains(&pr),
            "air's Pr should be about 0.7, got {pr}"
        );
    }

    /// Reynolds number: `Re = ρvL/μ`.
    #[test]
    fn reynolds_number_matches_the_formula() {
        let (rho, vel, len, mu) = (1.225, 10.0, 1.0, 1.81e-5);
        let re = reynolds_number(rho, vel, len, mu).unwrap();
        let expect = rho * vel * len / mu;
        assert!(rel(re, expect) < 1e-12, "Re = {re}, expected {expect}");
        // Linearity: doubling the velocity doubles Re.
        let re2 = reynolds_number(rho, vel * 2.0, len, mu).unwrap();
        assert!(
            rel(re2, 2.0 * re) < 1e-12,
            "Re should be linear in velocity"
        );
    }

    /// Van der Waals critical point: `Tc = 8a/(27Rb)`, `Pc = a/(27b²)`, `Vc = 3b`.
    ///
    /// The return order is `(tc, pc, vc)` (per the function docs).
    #[test]
    fn van_der_waals_critical_point_matches_the_formulas() {
        let (a, b) = (1.0, 1.0e-3);
        let (tc, pc, vc) = van_der_waals_critical_point(a, b).unwrap();
        assert!(rel(tc, 8.0 * a / (27.0 * R * b)) < 1e-12, "Tc = {tc}");
        assert!(rel(pc, a / (27.0 * b * b)) < 1e-12, "Pc = {pc}");
        assert!(rel(vc, 3.0 * b) < 1e-12, "Vc = {vc}");
        // Compressibility factor Zc = Pc·Vc/(R·Tc) = 3/8 - the universal constant of a van der Waals gas.
        let zc = pc * vc / (R * tc);
        assert!(rel(zc, 0.375) < 1e-12, "Zc should be 3/8, got {zc}");
    }

    // ── Relativity: analytic values + identities ─────────────────────────────────────────────

    /// At beta = 0.6, gamma = 1.25 - an **exact** rational number, good as a reference point.
    const BETA: f64 = 0.6;
    const GAMMA: f64 = 1.25;

    /// `γ = 1/√(1−β²)` equals exactly 1.25 at β = 0.6.
    ///
    /// Verify this premise first; every later relativity assertion depends on it.
    #[test]
    fn gamma_benchmark_is_exact() {
        let g = 1.0 / (1.0 - BETA * BETA).sqrt();
        assert!((g - GAMMA).abs() < 1e-15, "γ(0.6c) = {g}, expected 1.25");
    }

    /// Total energy `E = γmc²` and momentum `p = γmv`.
    #[test]
    fn relativistic_energy_and_momentum_match_the_formulas() {
        let m = 1.0;
        let e = relativistic_total_energy(m, GAMMA).unwrap();
        assert!(rel(e, GAMMA * m * C * C) < 1e-12, "E = {e}");

        let p = relativistic_momentum(m, BETA * C).unwrap();
        assert!(rel(p, GAMMA * m * BETA * C) < 1e-12, "p = {p}");
    }

    /// **Identity**: `E² − (pc)² = (mc²)²` (the relativistic dispersion relation).
    ///
    /// This is the strongest line: it ties together **three independent functions** - total energy, momentum, and
    /// "energy from momentum". If any is wrong, the identity breaks.
    ///
    /// It is also independent of sign conventions and unit systems: as long as the three are mutually consistent, the identity holds.
    #[test]
    fn relativistic_dispersion_relation_holds() {
        let m = 1.0;
        for beta in [0.1f64, 0.3, 0.5, 0.6, 0.8, 0.95] {
            let gamma = 1.0 / (1.0 - beta * beta).sqrt();
            let e = relativistic_total_energy(m, gamma).unwrap();
            let p = relativistic_momentum(m, beta * C).unwrap();
            let lhs = e * e - (p * C) * (p * C);
            let rhs = (m * C * C) * (m * C * C);
            assert!(
                rel(lhs, rhs) < 1e-10,
                "β={beta}: E²−(pc)² = {lhs:.6e}, expected (mc²)² = {rhs:.6e}"
            );
        }
    }

    /// **Identity**: `relativistic_energy_from_momentum(m, p)` must equal
    /// `relativistic_total_energy(m, γ)` (when `p = γmv`).
    ///
    /// Two paths compute the same physical quantity and must agree.
    #[test]
    fn energy_from_momentum_agrees_with_total_energy() {
        let m = 2.0;
        for beta in [0.2f64, 0.5, 0.7, 0.9] {
            let gamma = 1.0 / (1.0 - beta * beta).sqrt();
            let p = relativistic_momentum(m, beta * C).unwrap();
            let e1 = relativistic_energy_from_momentum(m, p).unwrap();
            let e2 = relativistic_total_energy(m, gamma).unwrap();
            assert!(
                rel(e1, e2) < 1e-10,
                "β={beta}: from momentum {e1:.6e} vs from γ {e2:.6e}"
            );
        }
    }

    /// At rest `E = mc²` and `p = 0`.
    #[test]
    fn at_rest_energy_is_rest_mass_and_momentum_is_zero() {
        let m = 3.0;
        let e = relativistic_total_energy(m, 1.0).unwrap();
        assert!(rel(e, m * C * C) < 1e-12);
        let p = relativistic_momentum(m, 0.0).unwrap();
        assert!(p.abs() < 1e-30, "rest momentum should be 0, got {p}");
    }

    /// Longitudinal Doppler effect: **round-trip reciprocity** `f_approaching · f_receding = f²`.
    ///
    /// This does not depend on whether "approaching is true" means blue shift or red shift - either way,
    /// the product of the two directions is `f²`.
    #[test]
    fn longitudinal_doppler_is_reciprocal() {
        let f = 1000.0;
        for beta in [0.1f64, 0.3, 0.6] {
            let v = beta * C;
            let up = relativistic_doppler_longitudinal(f, v, true).unwrap();
            let down = relativistic_doppler_longitudinal(f, v, false).unwrap();
            assert!(
                rel(up * down, f * f) < 1e-10,
                "β={beta}: f⁺·f⁻ = {:.6}, expected f² = {:.6}",
                up * down,
                f * f
            );
            // The two directions must be shifted oppositely.
            assert!(
                (up > f) != (down > f),
                "β={beta}: one direction must be blue-shifted and the other red-shifted"
            );
        }
    }

    /// Cosmological redshift: `z = 1/a − 1`.
    #[test]
    fn cosmological_redshift_matches_the_scale_factor_formula() {
        for a in [1.0, 0.5, 0.25, 0.1] {
            let z = cosmological_redshift(a).unwrap();
            let expect = 1.0 / a - 1.0;
            assert!(rel(z, expect) < 1e-12, "z(a={a}) = {z}, expected {expect}");
        }
        // Today (a = 1) the redshift must be zero.
        assert!(cosmological_redshift(1.0).unwrap().abs() < 1e-15);
    }

    /// Wavelength redshift: `z = (λ_obs − λ_emit)/λ_emit`.
    #[test]
    fn wavelength_redshift_matches_the_definition() {
        let (obs, emit) = (656.3, 486.1);
        let z = redshift_from_wavelengths(obs, emit).unwrap();
        let expect = (obs - emit) / emit;
        assert!(rel(z, expect) < 1e-12, "z = {z}, expected {expect}");
        // z = 0 with no shift.
        assert!(redshift_from_wavelengths(500.0, 500.0).unwrap().abs() < 1e-15);
    }

    /// Schwarzschild ISCO: `r = 6GM/c²`; photon sphere: `r = 3GM/c²`.
    ///
    /// Their ratio is **exactly 2** - a universal constant ratio independent of `M`, `G` and `c`,
    /// hence the cleanest cross-check.
    #[test]
    fn schwarzschild_radii_have_the_textbook_ratio() {
        let m = 1.989e30; // solar mass
        let isco = schwarzschild_isco(m, G).unwrap();
        let photon = photon_sphere_radius(m, G).unwrap();
        let rs = 2.0 * G * m / (C * C);

        assert!(
            rel(isco, 3.0 * rs) < 1e-12,
            "ISCO should be 3·rs, got {isco}"
        );
        assert!(
            rel(photon, 1.5 * rs) < 1e-12,
            "the photon sphere should be 1.5·rs, got {photon}"
        );
        assert!(
            rel(isco / photon, 2.0) < 1e-12,
            "ISCO / photon sphere should be 2"
        );
    }

    /// **Weak-field limit** of gravitational redshift: `z ≈ GM/(rc²)`.
    ///
    /// Only the weak field (`r ≫ rs`) is asserted - there every reasonable implementation converges to the same order, unaffected by
    /// whether an exact or approximate expression is used.
    #[test]
    fn gravitational_redshift_has_the_weak_field_limit() {
        let m = 1.989e30;
        let rs = 2.0 * G * m / (C * C);
        let r = 1000.0 * rs; // deep weak field
        let z = gravitational_redshift(m, r, G).unwrap();
        let expect = G * m / (r * C * C);
        assert!(
            rel(z, expect) < 1e-3,
            "weak-field redshift z = {z:.6e}, expected GM/(rc²) = {expect:.6e}"
        );
    }

    /// Chirp mass: `M_c = (m1·m2)^(3/5) / (m1+m2)^(1/5)`.
    ///
    /// For equal masses it reduces to `M_c = m/2^(1/5) · ...`; verify once via symmetry and once via the limit.
    #[test]
    fn chirp_mass_matches_the_formula_and_is_symmetric() {
        let (m1, m2) = (30.0, 10.0);
        let mc = chirp_mass(m1, m2).unwrap();
        let expect = (m1 * m2).powf(0.6) / (m1 + m2).powf(0.2);
        assert!(rel(mc, expect) < 1e-12, "M_c = {mc}, expected {expect}");

        // Symmetry: swapping the masses changes nothing.
        let mc_swap = chirp_mass(m2, m1).unwrap();
        assert!(
            rel(mc, mc_swap) < 1e-12,
            "the chirp mass should be symmetric"
        );

        // Equal masses m: M_c = m / 2^(1/5).
        let eq = chirp_mass(20.0, 20.0).unwrap();
        assert!(
            rel(eq, 20.0 / 2.0f64.powf(0.2)) < 1e-12,
            "equal-mass M_c = {eq}"
        );
    }

    /// Hubble recession velocity: `v = H0·d` (the low-redshift linear regime).
    #[test]
    fn hubble_recession_is_linear_in_distance() {
        let h0 = 70.0; // km/s/Mpc
        let d = 100.0; // Mpc
        let v = hubble_recession_velocity(d, h0).unwrap();
        // The implementation is the pure product `H0 · d`; units are the caller's responsibility (H0 in km/s/Mpc and d in Mpc
        // gives v in km/s). What is asserted here is **the product itself**, with no unit conversion.
        assert!(
            rel(v, h0 * d) < 1e-12,
            "v = {v}, expected H0·d = {}",
            h0 * d
        );
        // Linearity (unit-independent).
        let v2 = hubble_recession_velocity(d * 2.0, h0).unwrap();
        assert!(
            rel(v2, 2.0 * v) < 1e-12,
            "recession velocity should be linear in distance"
        );
    }

    // ── Plasma: identities first ────────────────────────────────────────────────

    /// Vacuum permeability (H/m). Since the 2019 SI it is a measured value, differing from `4π×10⁻⁷` by 6e-10 relative.
    const MU0: f64 = 1.256_637_062_12e-6;
    /// Boltzmann constant (J/K), SI definition.
    const KB: f64 = 1.380_649e-23;

    /// **Identity**: `r_L · ω_c = v_⟂`.
    ///
    /// The Larmor radius `r_L = m·v_⟂/(qB)` and the cyclotron frequency `ω_c = qB/m` are reciprocal -
    /// their product must give exactly the perpendicular velocity. This validates two functions at once and is **independent of the
    /// unit conventions of q, B and m** (as long as both agree).
    #[test]
    fn larmor_radius_times_gyrofrequency_is_perpendicular_velocity() {
        for (q, b, m, v) in [
            (1.602_176_634e-19, 0.01, 9.109e-31, 1.0e6), // electron
            (1.602_176_634e-19, 0.5, 1.673e-27, 1.0e5),  // proton
            (3.204_353_268e-19, 0.2, 6.644e-27, 5.0e4),  // alpha particle
        ] {
            let r = larmor_radius(m, v, q, b).unwrap();
            let w = gyrofrequency(q, b, m).unwrap();
            assert!(
                rel(r * w, v) < 1e-12,
                "r_L·ω_c = {:.6e}, expected v_⟂ = {v:.6e}",
                r * w
            );
            // Radius is linear in velocity and inverse in the field - catches defects like "divided by the wrong quantity".
            let r2 = larmor_radius(m, v * 2.0, q, b).unwrap();
            assert!(rel(r2, 2.0 * r) < 1e-12, "r_L should be linear in v_⟂");
            let r3 = larmor_radius(m, v, q, b * 2.0).unwrap();
            assert!(rel(r3, r / 2.0) < 1e-12, "r_L should be inverse in B");
        }
    }

    /// **Identity**: `sin²(θ_lc) · R_m = 1`.
    ///
    /// The loss cone is defined by `sin²(θ_lc) = B_min/B_max = 1/R_m`, so the two are reciprocal.
    /// This ties together two independent functions: the mirror ratio and the loss-cone angle.
    #[test]
    fn loss_cone_angle_is_the_inverse_of_the_mirror_ratio() {
        for (bmax, bmin) in [(2.0, 1.0), (10.0, 1.0), (1.5, 0.5)] {
            let rm = mirror_ratio(bmax, bmin).unwrap();
            assert!(rel(rm, bmax / bmin) < 1e-12, "R_m = {rm}");
            let theta = mirror_loss_cone_angle(bmax, bmin).unwrap();
            let sin2 = theta.sin().powi(2);
            assert!(
                rel(sin2 * rm, 1.0) < 1e-12,
                "sin²θ_lc · R_m = {:.10}, expected 1 (θ = {theta})",
                sin2 * rm
            );
            // The loss-cone angle should be in (0, π/2).
            assert!(theta > 0.0 && theta < std::f64::consts::FRAC_PI_2);
        }
    }

    /// **Identity**: the magnetosonic speeds satisfy `v_fast² + v_slow² = c_s² + v_A²`.
    ///
    /// This is the ideal-MHD dispersion relation: the fast and slow magnetosonic waves are the two roots of one quadratic, so
    /// the sum of the squared roots equals the coefficient sum. **It is independent of the propagation angle** - the most beautiful part,
    /// it must hold at every angle.
    #[test]
    fn magnetosonic_speeds_satisfy_the_dispersion_identity() {
        let (cs, va) = (300.0, 500.0);
        for deg in [0.0, 15.0, 30.0, 45.0, 60.0, 90.0] {
            let angle = deg * std::f64::consts::PI / 180.0;
            let (slow, _alfven, fast) = mhd_wave_speeds(cs, va, angle).unwrap();
            assert!(
                rel(fast * fast + slow * slow, cs * cs + va * va) < 1e-12,
                "θ={deg}°: v_fast²+v_slow² = {:.6}, expected {:.6}",
                fast * fast + slow * slow,
                cs * cs + va * va
            );
            assert!(
                fast >= slow,
                "θ={deg}°: the fast wave must not be slower than the slow wave"
            );
        }
    }

    /// The two angle limits of the magnetosonic waves:
    ///
    /// * **parallel** (`θ = 0`): `v_fast = max(cs, vA)`, `v_slow = min(cs, vA)`"
    /// * **perpendicular** (`θ = 90°`): `v_fast = √(cs² + vA²)`, `v_slow = 0`
    #[test]
    fn magnetosonic_speeds_have_the_right_limits() {
        let (cs, va) = (300.0, 500.0);

        let (slow0, _a0, fast0) = mhd_wave_speeds(cs, va, 0.0).unwrap();
        assert!(
            rel(fast0, va.max(cs)) < 1e-12,
            "parallel fast wave = {fast0}"
        );
        assert!(
            rel(slow0, va.min(cs)) < 1e-12,
            "parallel slow wave = {slow0}"
        );

        // The middle return value is the shear Alfvén speed: = v_A when parallel, non-propagating (0) when perpendicular.
        let (_, alfa0, _) = mhd_wave_speeds(cs, va, 0.0).unwrap();
        assert!(
            rel(alfa0, va) < 1e-12,
            "parallel Alfvén speed = {alfa0}, expected v_A"
        );

        let half_pi = std::f64::consts::FRAC_PI_2;
        let (slow90, alfa90, fast90) = mhd_wave_speeds(cs, va, half_pi).unwrap();
        assert!(
            alfa90.abs() < 1e-9,
            "the perpendicular Alfvén speed should be 0 (it cannot propagate perpendicularly), got {alfa90}"
        );
        assert!(
            rel(fast90, (cs * cs + va * va).sqrt()) < 1e-12,
            "perpendicular fast wave = {fast90}"
        );
        assert!(
            slow90.abs() < 1e-9,
            "the perpendicular slow wave should be 0, got {slow90}"
        );
    }

    /// Plasma beta: `β = 2μ₀·n·k·T / B²`.
    #[test]
    fn plasma_beta_matches_the_formula() {
        let (n, t, b) = (1.0e19, 1.0e6, 0.1);
        let beta = plasma_beta(n, t, b).unwrap();
        let expect = 2.0 * MU0 * n * KB * t / (b * b);
        assert!(rel(beta, expect) < 1e-6, "β = {beta}, expected {expect}");
        // beta is linear in temperature and inverse-square in the field.
        let beta_t = plasma_beta(n, t * 2.0, b).unwrap();
        assert!(rel(beta_t, 2.0 * beta) < 1e-12, "β should be linear in T");
        let beta_b = plasma_beta(n, t, b * 2.0).unwrap();
        assert!(rel(beta_b, beta / 4.0) < 1e-12, "β should be inverse in B²");
    }

    // ── Degenerate case: photon momentum (ROADMAP historical defect #3) ─────────────────────────────

    /// Build an all-zero particle report to receive the output.
    fn zero_particle() -> mps_formula::ffi::RelativisticParticle {
        mps_formula::ffi::RelativisticParticle {
            lorentz_factor: 0.0,
            total_energy: 0.0,
            kinetic_energy: 0.0,
            momentum_magnitude: 0.0,
            momentum: mps_formula::ffi::Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            rapidity: 0.0,
        }
    }

    /// **Axis-aligned photon** (the original trigger of the historical defect).
    ///
    /// The comment in `relativity.rs` states it plainly:
    ///
    /// > Earlier this multiplied the direction by `INFINITY`, so any axis-aligned
    /// > photon got `momentum = (inf, NaN, NaN)` (`0 * inf == NaN`) while the
    /// > function returned success.
    ///
    /// So this test pins that very input: `m = 0`, `v = (c, 0, 0)`. After the fix
    /// `momentum` must be the **unit direction** `(1, 0, 0)`, and none of the three components may be `NaN`/`inf`.
    ///
    /// Each of the three axes is tested - `0 * inf == NaN` only fires on **zero components**, so testing only
    /// the diagonal would miss it (all three diagonal components are non-zero).
    #[test]
    fn axis_aligned_photon_momentum_is_a_unit_vector_not_nan() {
        let cases = [
            (
                mps_formula::ffi::Vec3 {
                    x: C,
                    y: 0.0,
                    z: 0.0,
                },
                [1.0, 0.0, 0.0],
            ),
            (
                mps_formula::ffi::Vec3 {
                    x: 0.0,
                    y: C,
                    z: 0.0,
                },
                [0.0, 1.0, 0.0],
            ),
            (
                mps_formula::ffi::Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: C,
                },
                [0.0, 0.0, 1.0],
            ),
        ];
        for (velocity, expect) in cases {
            let mut out = zero_particle();
            let ok = mps_formula::relativity::rel_particle_properties(0.0, velocity, &mut out);
            assert_eq!(ok, mps_formula::ffi::Bool::TRUE);

            let m = out.momentum;
            assert!(
                m.x.is_finite() && m.y.is_finite() && m.z.is_finite(),
                "photon momentum has a non-finite component: ({}, {}, {})",
                m.x,
                m.y,
                m.z
            );
            assert!(
                (m.x - expect[0]).abs() < 1e-12
                    && (m.y - expect[1]).abs() < 1e-12
                    && (m.z - expect[2]).abs() < 1e-12,
                "photon momentum direction should be {expect:?}, got ({}, {}, {})",
                m.x,
                m.y,
                m.z
            );
            // Unit vector: the length must be 1 (not INFINITY).
            let len = (m.x * m.x + m.y * m.y + m.z * m.z).sqrt();
            assert!(
                (len - 1.0).abs() < 1e-12,
                "momentum direction length = {len}"
            );
        }
    }

    /// Oblique photon: the momentum must be a **normalized direction** of length 1.
    #[test]
    fn diagonal_photon_momentum_is_normalised() {
        let s = 1.0 / 3.0f64.sqrt();
        let velocity = mps_formula::ffi::Vec3 {
            x: C * s,
            y: C * s,
            z: C * s,
        };
        let mut out = zero_particle();
        assert_eq!(
            mps_formula::relativity::rel_particle_properties(0.0, velocity, &mut out),
            mps_formula::ffi::Bool::TRUE
        );
        let m = out.momentum;
        for (name, got, want) in [("x", m.x, s), ("y", m.y, s), ("z", m.z, s)] {
            assert!(
                (got - want).abs() < 1e-12,
                "momentum {name} = {got}, expected {want}"
            );
        }
    }

    /// `momentum_magnitude` is `INFINITY` for a photon (**a documented convention**, not a bug).
    ///
    /// This assertion nails what the docs say to what the code does - if someone later changes it to
    /// a finite value, the test reminds them to update the docs too.
    ///
    /// Recording a **design tension** along the way: physically a photon's momentum is finite (`p = E/c`);
    /// the `INFINITY` here is the indeterminate-form product of `γmv` as `γ→∞, m→0`. The function chooses
    /// `INFINITY` to mean "no rest frame", giving the direction separately as a unit vector. That is a defensible trade-off,
    /// but it is inconsistent with the "returning TRUE means finite values" convention - noted here.
    #[test]
    fn photon_momentum_magnitude_is_documented_as_infinite() {
        let velocity = mps_formula::ffi::Vec3 {
            x: C,
            y: 0.0,
            z: 0.0,
        };
        let mut out = zero_particle();
        assert_eq!(
            mps_formula::relativity::rel_particle_properties(0.0, velocity, &mut out),
            mps_formula::ffi::Bool::TRUE
        );
        assert!(out.momentum_magnitude.is_infinite());
        assert!(out.lorentz_factor.is_infinite());
    }

    /// Massive particle: `p = γmv`, with the direction along the velocity.
    #[test]
    fn massive_particle_momentum_follows_gamma_mv() {
        let velocity = mps_formula::ffi::Vec3 {
            x: BETA * C,
            y: 0.0,
            z: 0.0,
        };
        let mut out = zero_particle();
        assert_eq!(
            mps_formula::relativity::rel_particle_properties(1.0, velocity, &mut out),
            mps_formula::ffi::Bool::TRUE
        );
        assert!(
            rel(out.lorentz_factor, GAMMA) < 1e-12,
            "γ = {}",
            out.lorentz_factor
        );
        assert!(
            rel(out.momentum_magnitude, GAMMA * BETA * C) < 1e-12,
            "|p| = {}",
            out.momentum_magnitude
        );
        assert!(rel(out.momentum.x, GAMMA * BETA * C) < 1e-12);
        assert!(out.momentum.y.abs() < 1e-12 && out.momentum.z.abs() < 1e-12);
        // Total energy and kinetic energy: E = γmc², K = (γ−1)mc².
        assert!(rel(out.total_energy, GAMMA * C * C) < 1e-12);
        assert!(rel(out.kinetic_energy, (GAMMA - 1.0) * C * C) < 1e-12);
    }

    /// Zero mass with a speed below `c` is **invalid input** and must be rejected rather than returning a meaningless value.
    #[test]
    fn massless_below_c_is_rejected() {
        let velocity = mps_formula::ffi::Vec3 {
            x: 0.5 * C,
            y: 0.0,
            z: 0.0,
        };
        let mut out = zero_particle();
        assert_eq!(
            mps_formula::relativity::rel_particle_properties(0.0, velocity, &mut out),
            mps_formula::ffi::Bool::FALSE
        );
        // Negative mass is equally invalid.
        let mut out2 = zero_particle();
        assert_eq!(
            mps_formula::relativity::rel_particle_properties(
                -1.0,
                mps_formula::ffi::Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0
                },
                &mut out2
            ),
            mps_formula::ffi::Bool::FALSE
        );
    }

    // ── SPH force accounting (ROADMAP historical defect #1) ───────────────────────────────────────

    fn sph_p(pos: [f64; 3], density: f64, pressure: f64) -> mps_core::rapier::ffi::SphParticle {
        mps_core::rapier::ffi::SphParticle {
            position: mps_core::rapier::ffi::Vec3 {
                x: pos[0],
                y: pos[1],
                z: pos[2],
            },
            velocity: mps_core::rapier::ffi::Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            mass: 1.0,
            density,
            pressure,
        }
    }

    fn zero_report() -> mps_core::rapier::ffi::SphForceReport {
        let z = || mps_core::rapier::ffi::Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        mps_core::rapier::ffi::SphForceReport {
            density: 0.0,
            pressure: 0.0,
            pressure_force: z(),
            viscosity_force: z(),
            surface_tension_force: z(),
            total_force: z(),
        }
    }

    /// Symmetric pair: **Newton's third law** - the pressure forces on the two particles must be equal and opposite.
    ///
    /// This catches the "SPH self-contribution counted twice" named in ROADMAP and any asymmetric neighbour traversal:
    /// if a particle counts itself as a neighbour, or the neighbour loop misses one direction, equal-and-opposite breaks.
    ///
    /// Viscosity and surface tension are switched off, leaving only the pressure term - pressure is the central force.
    #[test]
    fn sph_pair_forces_are_equal_and_opposite() {
        let h = 1.2;
        let d = 1.0;
        let particles = [
            sph_p([-d * 0.5, 0.0, 0.0], 1000.0, 500.0),
            sph_p([d * 0.5, 0.0, 0.0], 1000.0, 500.0),
        ];
        let eval = |target: mps_core::rapier::ffi::SphParticle| {
            let mut out = zero_report();
            let ok = mps_core::rapier::fluid::fluid_sph_estimate_forces(
                target,
                particles.as_ptr(),
                particles.len() as u32,
                h,
                2000.0, // gas_constant
                1000.0, // rest_density
                0.0,    // viscosity
                0.0,    // surface_tension
                &mut out,
            );
            assert_eq!(ok, mps_core::rapier::ffi::Bool::TRUE);
            out.total_force
        };

        let fa = eval(particles[0]);
        let fb = eval(particles[1]);

        // The force must be significant (otherwise equal-and-opposite is trivially true).
        let mag = (fa.x * fa.x + fa.y * fa.y + fa.z * fa.z).sqrt();
        assert!(
            mag > 1e-6,
            "the pressure force must be non-zero, otherwise the third-law assertion is vacuous: {mag}"
        );

        // Equal and opposite.
        let scale = mag.max(1e-30);
        assert!(
            ((fa.x + fb.x) / scale).abs() < 1e-9,
            "the third law fails along x: {:.6} + {:.6}",
            fa.x,
            fb.x
        );
        assert!(
            ((fa.y + fb.y) / scale).abs() < 1e-9,
            "the third law fails along y"
        );
        assert!(
            ((fa.z + fb.z) / scale).abs() < 1e-9,
            "the third law fails along z"
        );

        // Repulsion: A is at -x and B at +x, so A should be pushed towards -x and B towards +x.
        assert!(fa.x < 0.0, "A should be pushed towards -x, got {:.6}", fa.x);
        assert!(fb.x > 0.0, "B should be pushed towards +x, got {:.6}", fb.x);
    }

    /// The total force on an isolated particle (no neighbours) must be **exactly zero**.
    ///
    /// This is the most direct test of "self-contribution": if a particle counts itself as a neighbour and the kernel gradient at `r = 0`
    /// is not correctly zero, a spurious self-force appears - which would make the whole fluid spontaneously accelerate.
    #[test]
    fn isolated_particle_feels_no_force() {
        let particles = [sph_p([0.0, 0.0, 0.0], 1000.0, 500.0)];
        let mut out = zero_report();
        assert_eq!(
            mps_core::rapier::fluid::fluid_sph_estimate_forces(
                particles[0],
                particles.as_ptr(),
                1,
                1.2,
                2000.0,
                1000.0,
                0.0,
                0.0,
                &mut out,
            ),
            mps_core::rapier::ffi::Bool::TRUE
        );
        let f = out.total_force;
        assert_eq!(
            f.x, 0.0,
            "an isolated particle must feel no self-force along x"
        );
        assert_eq!(
            f.y, 0.0,
            "an isolated particle must feel no self-force along y"
        );
        assert_eq!(
            f.z, 0.0,
            "an isolated particle must feel no self-force along z"
        );
    }

    /// The total force on the centre particle of a symmetric lattice must be zero (net force cancels).
    ///
    /// The 6 face neighbours are symmetric about the centre, so the pressure terms cancel pair by pair. This depends on no coefficient value -
    /// as long as the neighbour traversal is **symmetric and complete**, the net force must be zero.
    #[test]
    fn symmetric_lattice_centre_feels_no_net_force() {
        let d = 1.0;
        let h = 1.2;
        let mut particles = vec![sph_p([0.0, 0.0, 0.0], 1000.0, 500.0)];
        for axis in 0..3 {
            for sign in [-1.0, 1.0] {
                let mut p = [0.0, 0.0, 0.0];
                p[axis] = sign * d;
                particles.push(sph_p(p, 1000.0, 500.0));
            }
        }
        let mut out = zero_report();
        assert_eq!(
            mps_core::rapier::fluid::fluid_sph_estimate_forces(
                particles[0],
                particles.as_ptr(),
                particles.len() as u32,
                h,
                2000.0,
                1000.0,
                0.0,
                0.0,
                &mut out,
            ),
            mps_core::rapier::ffi::Bool::TRUE
        );
        let f = out.total_force;
        let scale = out.pressure.abs().max(1.0);
        assert!(
            f.x.abs() < 1e-9 * scale && f.y.abs() < 1e-9 * scale && f.z.abs() < 1e-9 * scale,
            "the net force at the centre of a symmetric lattice should be zero, got ({:.3e}, {:.3e}, {:.3e})",
            f.x,
            f.y,
            f.z
        );
    }
}
