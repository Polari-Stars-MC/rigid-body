use dioxus::prelude::*;
use dioxus_i18n::t;

// Same rule as the other tutorial pages: every snippet is a module constant and
// never an `rsx!` literal, because a literal is parsed as a format string and a
// brace in C or Java would start an interpolation.

const MM_ABI_C: &str = r##"/* C: every entry returns Bool and writes one f64. There is no world handle. */
double strain = 0.0;
struct Bool ok = material_mechanics_hookes_law_uniaxial(200.0e6, 200.0e9, &strain);
if (ok._0 == 0) {
    /* false: null out, an input outside the domain, or a non-finite result */
    uint32_t code = last_error_code();          /* 2 = ERR_INVALID_ARGUMENT, 1 = ERR_NULL_POINTER */
    const char *why = last_error_message();
}
/* strain == 1.0e-3: 200 MPa over 200 GPa */"##;

const MM_ABI_JAVA: &str = r##"// MPSNative.java — the 24 material-mechanics natives, grouped like the C header.
package org.polaris2023.mps;

public final class MPSNative {
    private MPSNative() {}

    // Elasticity and stress evaluation
    public static native boolean materialMechanicsHookesLawUniaxial(double stress, double youngs_modulus, long out);
    public static native boolean materialMechanicsStressFromStrain(double youngs_modulus, double strain, long out);
    public static native boolean materialMechanicsShearModulus(double youngs_modulus, double poisson_ratio, long out);
    public static native boolean materialMechanicsBulkModulus(double youngs_modulus, double poisson_ratio, long out);
    public static native boolean materialMechanicsLameLambda(double youngs_modulus, double poisson_ratio, long out);
    public static native boolean materialMechanicsVonMisesStress(double sx, double sy, double sz, double txy, double tyz, double tzx, long out);
    public static native boolean materialMechanicsPrincipalStresses(double sx, double sy, double sz, double txy, double tyz, double tzx, long out);
    public static native boolean materialMechanicsTrescaShearStress(double sigma_1, double sigma_3, long out);

    // Yield
    public static native boolean materialMechanicsVonMisesYieldCheck(double von_mises_stress, double yield_stress, long out);
    public static native boolean materialMechanicsTrescaYieldCheck(double sigma_1, double sigma_3, double yield_stress, long out);

    // Fatigue
    public static native boolean materialMechanicsBasquinStressAmplitude(double cycles_to_failure, double fatigue_strength_coefficient, double fatigue_exponent, long out);
    public static native boolean materialMechanicsBasquinCyclesToFailure(double stress_amplitude, double fatigue_strength_coefficient, double fatigue_exponent, long out);
    public static native boolean materialMechanicsCoffinMansonStrainAmplitude(double cycles_to_failure, double ductility_coefficient, double ductility_exponent, long out);
    public static native boolean materialMechanicsGoodmanCorrection(double stress_amplitude, double mean_stress, double ultimate_tensile, long out);
    public static native boolean materialMechanicsMinersDamage(long ratios, int count, long out);

    // Fracture
    public static native boolean materialMechanicsKiCenterCrack(double stress, double crack_half_length, long out);
    public static native boolean materialMechanicsKiEdgeCrack(double stress, double crack_length, long out);
    public static native boolean materialMechanicsFractureCheck(double stress_intensity, double fracture_toughness, long out);
    public static native boolean materialMechanicsCriticalCrackLength(double stress, double fracture_toughness, long out);

    // Beam and column
    public static native boolean materialMechanicsBeamBendingStress(double bending_moment, double distance_from_neutral_axis, double area_moment_of_inertia, long out);
    public static native boolean materialMechanicsBeamDeflectionCenterPointLoad(double load, double span, double youngs_modulus, double moment_of_inertia, long out);
    public static native boolean materialMechanicsEulerBucklingLoad(double youngs_modulus, double moment_of_inertia, double effective_length_factor, double column_length, long out);
    public static native boolean materialMechanicsSlendernessRatio(double effective_length_factor, double column_length, double radius_of_gyration, long out);

    // Creep
    public static native boolean materialMechanicsNortonCreepRate(double stress, double temperature, double a, double n, double activation_energy, double gas_constant, long out);
}"##;

const MM_STRAIN_JAVA: &str = r##"// One f64 out slot and one helper: a false answer is an exception, never a stale value.
interface Call { boolean apply(long out); }

static double call(Call entry, MemorySegment out) {
    if (!entry.apply(out.address()))
        throw new IllegalStateException("entry rejected: " + abiLastErrorCode());
    return out.get(ValueLayout.JAVA_DOUBLE, 0);
}

final double E = 200.0e9, NU = 0.30;

try (Arena arena = Arena.ofConfined()) {
    MemorySegment out = arena.allocate(8);

    double g = call(o -> materialMechanicsShearModulus(E, NU, o), out);          // 76.923 GPa
    double k = call(o -> materialMechanicsBulkModulus(E, NU, o), out);           // 166.667 GPa
    double l = call(o -> materialMechanicsLameLambda(E, NU, o), out);            // 115.385 GPa

    double strain = call(o -> materialMechanicsHookesLawUniaxial(200.0e6, E, o), out);  // 1.0e-3
    double stress = call(o -> materialMechanicsStressFromStrain(E, strain, o), out);    // 200.0 MPa

    double i = 0.02 * Math.pow(0.06, 3) / 12.0;                                  // 3.6e-7 m^4
    double sigma = call(o -> materialMechanicsBeamBendingStress(2400.0, 0.03, i, o), out); // 200 MPa

    double vm = call(o -> materialMechanicsVonMisesStress(sigma, 0, 0, 0, 0, 0, o), out);

    MemorySegment p = arena.allocate(24);                                        // sigma_1, sigma_2, sigma_3
    if (!materialMechanicsPrincipalStresses(sigma, 0, 0, 0, 0, 0, p.address()))
        throw new IllegalStateException("principal stresses rejected: " + abiLastErrorCode());
    double s1 = p.get(ValueLayout.JAVA_DOUBLE, 0);
    double s3 = p.get(ValueLayout.JAVA_DOUBLE, 16);
}"##;

const MM_STRAIN_RUST: &str = r##"use mps_formula::material_mechanics::{
    goodman_correction, principal_stresses, stress_from_strain, von_mises_stress,
};

let sigma = stress_from_strain(200.0e9, 1.0e-3).expect("E > 0");   // 200.0 MPa
let vm = von_mises_stress(sigma, 0.0, 0.0, 0.0, 0.0, 0.0).expect("finite tensor");

// Pure shear txy = 60 MPa: (sigma_1, sigma_2, sigma_3) = (60, 0, -60) MPa
let (s1, s2, s3) = principal_stresses(0.0, 0.0, 0.0, 60.0e6, 0.0, 0.0).expect("valid tensor");

let sa_eq = goodman_correction(200.0e6, 200.0e6, 800.0e6).expect("sigma_uts > 0");  // 266.667 MPa
// Option is the whole failure channel, in Rust and across the C ABI"##;

const MM_YIELD_JAVA: &str = r##"final double SY = 600.0e6;              // Pa
double peak = 400.0e6;                  // mean + alternating, from the bending entries

try (Arena arena = Arena.ofConfined()) {
    MemorySegment out = arena.allocate(8);

    double vm = call(o -> materialMechanicsVonMisesStress(peak, 0, 0, 0, 0, 0, o), out);
    double ur = call(o -> materialMechanicsVonMisesYieldCheck(vm, SY, o), out);   // 0.667
    double safety = 1.0 / ur;                                                    // 1.500

    double tau = call(o -> materialMechanicsTrescaShearStress(peak, 0.0, o), out);     // 200 MPa
    double tr  = call(o -> materialMechanicsTrescaYieldCheck(peak, 0.0, SY, o), out);  // 0.667
}"##;

const MM_FATIGUE_JAVA: &str = r##"final double SU = 800.0e6, SF = 1200.0e6, B = -0.09;
final double[] mean = { 200.0e6, 166.667e6 };
final double[] amp  = { 200.0e6, 166.667e6 };
final double[] n    = { 2.0e6, 8.0e6 };

try (Arena arena = Arena.ofConfined()) {
    MemorySegment out = arena.allocate(8);
    MemorySegment ratios = arena.allocate(8L * n.length);

    for (int i = 0; i < n.length; i++) {
        final double a = amp[i], m = mean[i];
        double saEq = call(o -> materialMechanicsGoodmanCorrection(a, m, SU, o), out);
        double nf   = call(o -> materialMechanicsBasquinCyclesToFailure(saEq, SF, B, o), out);
        ratios.setAtIndex(ValueLayout.JAVA_DOUBLE, i, n[i] / nf);
        System.out.printf("sa %.1f -> saEq %.1f MPa, Nf %.3e%n", a / 1e6, saEq / 1e6, nf);
    }

    double damage = call(o -> materialMechanicsMinersDamage(ratios.address(), n.length, o), out);
    System.out.printf("Miner damage %.4f%n", damage);   // 0.2848
}"##;

const MM_FRACTURE_JAVA: &str = r##"final double KIC = 50.0e6;      // Pa * sqrt(m): 50 MPa m^0.5
double peak = 400.0e6;          // worst load block, in Pa

try (Arena arena = Arena.ofConfined()) {
    MemorySegment out = arena.allocate(8);

    double ki = call(o -> materialMechanicsKiEdgeCrack(peak, 2.0e-3, o), out);          // 35.51 MPa m^0.5
    double kr = call(o -> materialMechanicsFractureCheck(ki, KIC, o), out);             // 0.710
    double ac = call(o -> materialMechanicsCriticalCrackLength(peak, KIC, o), out);     // 4.974e-3 m

    // The critical length entry solves the centre-crack equation. For this edge
    // crack the same toughness arrives at ac / 1.12^2, that is 3.964 mm.
    System.out.printf("K_I %.2f MPa m^0.5 (%.2f of K_IC), a_c %.2f mm%n",
            ki / 1e6, kr, ac * 1e3);
}"##;

const MM_BRACKET_JAVA: &str = r##"// The bracket: a 0.40 m cantilever arm with a 20 mm x 60 mm section, loaded at the tip.
final double E = 200.0e9, SY = 600.0e6, SU = 800.0e6;
final double KIC = 50.0e6, SF = 1200.0e6, B = -0.09;
final double L = 0.40, W = 0.02, H = 0.06;
final double I = W * H * H * H / 12.0;     // 3.6e-7 m^4
final double C = H / 2.0;                  // 0.03 m

// Two blocks, each from P_min to P_max: 0..12 kN for 2e6 cycles, then 0..10 kN for 8e6.
double[][] blocks = { { 12_000.0, 0.0, 2.0e6 }, { 10_000.0, 0.0, 8.0e6 } };

try (Arena arena = Arena.ofConfined()) {
    MemorySegment out = arena.allocate(8);
    MemorySegment ratios = arena.allocate(8L * blocks.length);
    double peakAll = 0.0;

    for (int i = 0; i < blocks.length; i++) {
        double pm = (blocks[i][0] + blocks[i][1]) / 2.0;   // mean load
        double pa = (blocks[i][0] - blocks[i][1]) / 2.0;   // alternating load
        final double mm = pm * L, ma = pa * L;             // root bending moments

        double sm = call(o -> materialMechanicsBeamBendingStress(mm, C, I, o), out);
        double sa = call(o -> materialMechanicsBeamBendingStress(ma, C, I, o), out);
        final double peak = sm + sa;
        peakAll = Math.max(peakAll, peak);

        double vm = call(o -> materialMechanicsVonMisesStress(peak, 0, 0, 0, 0, 0, o), out);
        double ur = call(o -> materialMechanicsVonMisesYieldCheck(vm, SY, o), out);
        double saEq = call(o -> materialMechanicsGoodmanCorrection(sa, sm, SU, o), out);
        double nf = call(o -> materialMechanicsBasquinCyclesToFailure(saEq, SF, B, o), out);
        ratios.setAtIndex(ValueLayout.JAVA_DOUBLE, i, blocks[i][2] / nf);

        System.out.printf("block %d: sm %.1f sa %.1f peak %.1f MPa, safety %.3f, "
                        + "saEq %.1f MPa, Nf %.3e, n/Nf %.4f%n",
                i, sm / 1e6, sa / 1e6, peak / 1e6, 1.0 / ur,
                saEq / 1e6, nf, blocks[i][2] / nf);
    }

    double damage = call(o -> materialMechanicsMinersDamage(ratios.address(), blocks.length, o), out);
    double ki = call(o -> materialMechanicsKiEdgeCrack(peakAll, 2.0e-3, o), out);
    double kr = call(o -> materialMechanicsFractureCheck(ki, KIC, o), out);
    double ac = call(o -> materialMechanicsCriticalCrackLength(peakAll, KIC, o), out);

    System.out.printf("damage %.3f, K_I %.2f MPa m^0.5 (%.2f of K_IC), a_c %.2f mm%n",
            damage, ki / 1e6, kr, ac * 1e3);
}"##;

const MM_OUTPUT: &str = r##"block 0: sm 200.0 sa 200.0 peak 400.0 MPa, safety 1.500, saEq 266.7 MPa, Nf 9.055e+06, n/Nf 0.2209
block 1: sm 166.7 sa 166.7 peak 333.3 MPa, safety 1.800, saEq 210.5 MPa, Nf 1.252e+08, n/Nf 0.0639
damage 0.285, K_I 35.51 MPa m^0.5 (0.71 of K_IC), a_c 4.97 mm"##;

/// Material mechanics and fatigue — from a cyclic load to yield, life and fracture.
///
/// Prose lives in `i18n/locales/*.ftl` (`mm-*`); code lives in the constants above
/// so a snippet can never be mangled by the i18n pipeline. Every native method
/// referenced is one of the 24 `materialMechanics*` JNI entries, every C entry
/// named is one of the 24 `material_mechanics_*` header functions, and the only
/// other names in the failure paths are `abiLastErrorCode` / `last_error_code`.
pub fn MaterialTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-material", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("mm-tag") } }
                h1 { class: "page-title", { t!("mm-title") } }
                p { class: "page-desc", { t!("mm-desc") } }
            }
            div { class: "page-index", "T·11" }
        }

            // ── Intro + 1. Model and inputs ─────────────────────────────
            div { class: "section-card",
                p { class: "p-lead", { t!("mm-intro") } }
                h2 { class: "section-heading", { t!("mm-s1-title") } }
                p { class: "p-muted", { t!("mm-s1-p1") } }
                p { class: "p-muted", { t!("mm-s1-p2") } }
                div { class: "code-block",
                    pre { code { { MM_ABI_C } } }
                }
                p { class: "p-muted", { t!("mm-s1-p3") } }
                div { class: "code-block",
                    pre { code { { MM_ABI_JAVA } } }
                }
            }

            // ── 2. Stress and strain ────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("mm-s2-title") } }
                p { class: "p-lead", { t!("mm-s2-p1") } }
                p { class: "p-muted", { t!("mm-s2-p2") } }
                div { class: "code-block",
                    pre { code { { MM_STRAIN_JAVA } } }
                }
                p { class: "p-muted", { t!("mm-s2-p3") } }
                div { class: "code-block",
                    pre { code { { MM_STRAIN_RUST } } }
                }
            }

            // ── 3. Yield and safety factor ──────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("mm-s3-title") } }
                p { class: "p-lead", { t!("mm-s3-p1") } }
                div { class: "code-block",
                    pre { code { { MM_YIELD_JAVA } } }
                }
                p { class: "p-muted", { t!("mm-s3-p2") } }
                p { class: "p-muted", { t!("mm-s3-p3") } }
            }

            // ── 4. Fatigue: S-N, mean stress, damage ────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("mm-s4-title") } }
                p { class: "p-lead", { t!("mm-s4-p1") } }
                p { class: "p-muted", { t!("mm-s4-p2") } }
                div { class: "code-block",
                    pre { code { { MM_FATIGUE_JAVA } } }
                }
                p { class: "p-muted", { t!("mm-s4-p3") } }
                p { class: "p-muted", { t!("mm-s4-p4") } }
            }

            // ── 5. Fracture ---------------------------------------------
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("mm-s5-title") } }
                p { class: "p-lead", { t!("mm-s5-p1") } }
                div { class: "code-block",
                    pre { code { { MM_FRACTURE_JAVA } } }
                }
                p { class: "p-muted", { t!("mm-s5-p2") } }
                p { class: "p-muted", { t!("mm-s5-p3") } }
            }

            // ── 6. Worked example ---------------------------------------
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("mm-s6-title") } }
                p { class: "p-lead", { t!("mm-s6-p1") } }
                p { class: "p-muted", { t!("mm-s6-p2") } }
                div { class: "code-block",
                    pre { code { { MM_BRACKET_JAVA } } }
                }
                p { class: "p-muted", { t!("mm-s6-p3") } }
                div { class: "code-block",
                    pre { code { { MM_OUTPUT } } }
                }
                p { class: "p-muted", { t!("mm-s6-p4") } }
                p { class: "p-muted", { t!("mm-s6-p5") } }
                ul { class: "ul-plain",
                    li { { t!("mm-s6-ul1") } }
                    li { { t!("mm-s6-ul2") } }
                    li { { t!("mm-s6-ul3") } }
                    li { { t!("mm-s6-ul4") } }
                    li { { t!("mm-s6-ul5") } }
                }
            }

        }
    }
}
