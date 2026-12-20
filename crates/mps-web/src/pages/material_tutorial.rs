use dioxus::prelude::*;
use dioxus_i18n::t;

// Same rule as the other tutorial pages: every snippet is a module constant and
// never an `rsx!` literal, because a literal is parsed as a format string and a
// brace in C or Java would start an interpolation.

const MM_ABI_C: &str = r##"/* ⟦C：每个入口都返回 Bool 并写入一个 f64。没有世界句柄。|C: every entry returns Bool and writes one f64. There is no world handle.⟧ */
double strain = 0.0;
struct Bool ok = material_mechanics_hookes_law_uniaxial(200.0e6, 200.0e9, &strain);
if (ok._0 == 0) {
    /* ⟦false：输出指针为空、输入超出定义域，或结果为非有限值|false: null out, an input outside the domain, or a non-finite result⟧ */
    uint32_t code = last_error_code();          /* ⟦2 = ERR_INVALID_ARGUMENT，1 = ERR_NULL_POINTER|2 = ERR_INVALID_ARGUMENT, 1 = ERR_NULL_POINTER⟧ */
    const char *why = last_error_message();
}
/* ⟦strain == 1.0e-3：200 MPa 除以 200 GPa|strain == 1.0e-3: 200 MPa over 200 GPa⟧ */"##;

const MM_ABI_JAVA: &str = r##"// ⟦MPSNative.java —— 24 个材料力学 native 方法，按 C 头文件的方式分组。|MPSNative.java — the 24 material-mechanics natives, grouped like the C header.⟧
package org.polaris2023.mps;

public final class MPSNative {
    private MPSNative() {}

    // ⟦弹性与应力求值|Elasticity and stress evaluation⟧
    public static native boolean materialMechanicsHookesLawUniaxial(double stress, double youngs_modulus, long out);
    public static native boolean materialMechanicsStressFromStrain(double youngs_modulus, double strain, long out);
    public static native boolean materialMechanicsShearModulus(double youngs_modulus, double poisson_ratio, long out);
    public static native boolean materialMechanicsBulkModulus(double youngs_modulus, double poisson_ratio, long out);
    public static native boolean materialMechanicsLameLambda(double youngs_modulus, double poisson_ratio, long out);
    public static native boolean materialMechanicsVonMisesStress(double sx, double sy, double sz, double txy, double tyz, double tzx, long out);
    public static native boolean materialMechanicsPrincipalStresses(double sx, double sy, double sz, double txy, double tyz, double tzx, long out);
    public static native boolean materialMechanicsTrescaShearStress(double sigma_1, double sigma_3, long out);

    // ⟦屈服|Yield⟧
    public static native boolean materialMechanicsVonMisesYieldCheck(double von_mises_stress, double yield_stress, long out);
    public static native boolean materialMechanicsTrescaYieldCheck(double sigma_1, double sigma_3, double yield_stress, long out);

    // ⟦疲劳|Fatigue⟧
    public static native boolean materialMechanicsBasquinStressAmplitude(double cycles_to_failure, double fatigue_strength_coefficient, double fatigue_exponent, long out);
    public static native boolean materialMechanicsBasquinCyclesToFailure(double stress_amplitude, double fatigue_strength_coefficient, double fatigue_exponent, long out);
    public static native boolean materialMechanicsCoffinMansonStrainAmplitude(double cycles_to_failure, double ductility_coefficient, double ductility_exponent, long out);
    public static native boolean materialMechanicsGoodmanCorrection(double stress_amplitude, double mean_stress, double ultimate_tensile, long out);
    public static native boolean materialMechanicsMinersDamage(long ratios, int count, long out);

    // ⟦断裂|Fracture⟧
    public static native boolean materialMechanicsKiCenterCrack(double stress, double crack_half_length, long out);
    public static native boolean materialMechanicsKiEdgeCrack(double stress, double crack_length, long out);
    public static native boolean materialMechanicsFractureCheck(double stress_intensity, double fracture_toughness, long out);
    public static native boolean materialMechanicsCriticalCrackLength(double stress, double fracture_toughness, long out);

    // ⟦梁与柱|Beam and column⟧
    public static native boolean materialMechanicsBeamBendingStress(double bending_moment, double distance_from_neutral_axis, double area_moment_of_inertia, long out);
    public static native boolean materialMechanicsBeamDeflectionCenterPointLoad(double load, double span, double youngs_modulus, double moment_of_inertia, long out);
    public static native boolean materialMechanicsEulerBucklingLoad(double youngs_modulus, double moment_of_inertia, double effective_length_factor, double column_length, long out);
    public static native boolean materialMechanicsSlendernessRatio(double effective_length_factor, double column_length, double radius_of_gyration, long out);

    // ⟦蠕变|Creep⟧
    public static native boolean materialMechanicsNortonCreepRate(double stress, double temperature, double a, double n, double activation_energy, double gas_constant, long out);
}"##;

const MM_STRAIN_JAVA: &str = r##"// ⟦一个 f64 输出槽和一个辅助函数：false 答案会抛出异常，绝不会留下过期值。|One f64 out slot and one helper: a false answer is an exception, never a stale value.⟧
interface Call { boolean apply(long out); }

static double call(Call entry, MemorySegment out) {
    if (!entry.apply(out.address()))
        throw new IllegalStateException("entry rejected: " + abiLastErrorCode());
    return out.get(ValueLayout.JAVA_DOUBLE, 0);
}

final double E = 200.0e9, NU = 0.30;

try (Arena arena = Arena.ofConfined()) {
    MemorySegment out = arena.allocate(8);

    double g = call(o -> materialMechanicsShearModulus(E, NU, o), out);          // ⟦76.923 GPa|76.923 GPa⟧
    double k = call(o -> materialMechanicsBulkModulus(E, NU, o), out);           // ⟦166.667 GPa|166.667 GPa⟧
    double l = call(o -> materialMechanicsLameLambda(E, NU, o), out);            // ⟦115.385 GPa|115.385 GPa⟧

    double strain = call(o -> materialMechanicsHookesLawUniaxial(200.0e6, E, o), out);  // ⟦1.0e-3|1.0e-3⟧
    double stress = call(o -> materialMechanicsStressFromStrain(E, strain, o), out);    // ⟦200.0 MPa|200.0 MPa⟧

    double i = 0.02 * Math.pow(0.06, 3) / 12.0;                                  // ⟦3.6e-7 m^4|3.6e-7 m^4⟧
    double sigma = call(o -> materialMechanicsBeamBendingStress(2400.0, 0.03, i, o), out); // ⟦200 MPa|200 MPa⟧

    double vm = call(o -> materialMechanicsVonMisesStress(sigma, 0, 0, 0, 0, 0, o), out);

    MemorySegment p = arena.allocate(24);                                        // ⟦sigma_1, sigma_2, sigma_3|sigma_1, sigma_2, sigma_3⟧
    if (!materialMechanicsPrincipalStresses(sigma, 0, 0, 0, 0, 0, p.address()))
        throw new IllegalStateException("principal stresses rejected: " + abiLastErrorCode());
    double s1 = p.get(ValueLayout.JAVA_DOUBLE, 0);
    double s3 = p.get(ValueLayout.JAVA_DOUBLE, 16);
}"##;

const MM_STRAIN_RUST: &str = r##"use mps_formula::material_mechanics::{
    goodman_correction, principal_stresses, stress_from_strain, von_mises_stress,
};

let sigma = stress_from_strain(200.0e9, 1.0e-3).expect("E > 0");   // ⟦200.0 MPa|200.0 MPa⟧
let vm = von_mises_stress(sigma, 0.0, 0.0, 0.0, 0.0, 0.0).expect("finite tensor");

// ⟦纯剪切 txy = 60 MPa：(sigma_1, sigma_2, sigma_3) = (60, 0, -60) MPa|Pure shear txy = 60 MPa: (sigma_1, sigma_2, sigma_3) = (60, 0, -60) MPa⟧
let (s1, s2, s3) = principal_stresses(0.0, 0.0, 0.0, 60.0e6, 0.0, 0.0).expect("valid tensor");

let sa_eq = goodman_correction(200.0e6, 200.0e6, 800.0e6).expect("sigma_uts > 0");  // ⟦266.667 MPa|266.667 MPa⟧
// ⟦Option 就是全部的失败通道，无论是在 Rust 中还是跨越 C ABI|Option is the whole failure channel, in Rust and across the C ABI⟧"##;

const MM_YIELD_JAVA: &str = r##"final double SY = 600.0e6;              // ⟦Pa|Pa⟧
double peak = 400.0e6;                  // ⟦均值 + 交变值，来自弯曲相关入口|mean + alternating, from the bending entries⟧

try (Arena arena = Arena.ofConfined()) {
    MemorySegment out = arena.allocate(8);

    double vm = call(o -> materialMechanicsVonMisesStress(peak, 0, 0, 0, 0, 0, o), out);
    double ur = call(o -> materialMechanicsVonMisesYieldCheck(vm, SY, o), out);   // ⟦0.667|0.667⟧
    double safety = 1.0 / ur;                                                    // ⟦1.500|1.500⟧

    double tau = call(o -> materialMechanicsTrescaShearStress(peak, 0.0, o), out);     // ⟦200 MPa|200 MPa⟧
    double tr  = call(o -> materialMechanicsTrescaYieldCheck(peak, 0.0, SY, o), out);  // ⟦0.667|0.667⟧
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
    System.out.printf("Miner damage %.4f%n", damage);   // ⟦0.2848|0.2848⟧
}"##;

const MM_FRACTURE_JAVA: &str = r##"final double KIC = 50.0e6;      // ⟦Pa * sqrt(m)：50 MPa m^0.5|Pa * sqrt(m): 50 MPa m^0.5⟧
double peak = 400.0e6;          // ⟦最不利载荷块，单位 Pa|worst load block, in Pa⟧

try (Arena arena = Arena.ofConfined()) {
    MemorySegment out = arena.allocate(8);

    double ki = call(o -> materialMechanicsKiEdgeCrack(peak, 2.0e-3, o), out);          // ⟦35.51 MPa m^0.5|35.51 MPa m^0.5⟧
    double kr = call(o -> materialMechanicsFractureCheck(ki, KIC, o), out);             // ⟦0.710|0.710⟧
    double ac = call(o -> materialMechanicsCriticalCrackLength(peak, KIC, o), out);     // ⟦4.974e-3 m|4.974e-3 m⟧

    // ⟦临界长度入口求解中心裂纹方程。对于这条边|The critical length entry solves the centre-crack equation. For this edge⟧
    // ⟦裂纹，同样的断裂韧性得到 ac / 1.12^2，即 3.964 mm。|crack the same toughness arrives at ac / 1.12^2, that is 3.964 mm.⟧
    System.out.printf("K_I %.2f MPa m^0.5 (%.2f of K_IC), a_c %.2f mm%n",
            ki / 1e6, kr, ac * 1e3);
}"##;

const MM_BRACKET_JAVA: &str = r##"// ⟦支架：0.40 m 悬臂梁，截面 20 mm x 60 mm，载荷作用于端部。|The bracket: a 0.40 m cantilever arm with a 20 mm x 60 mm section, loaded at the tip.⟧
final double E = 200.0e9, SY = 600.0e6, SU = 800.0e6;
final double KIC = 50.0e6, SF = 1200.0e6, B = -0.09;
final double L = 0.40, W = 0.02, H = 0.06;
final double I = W * H * H * H / 12.0;     // ⟦3.6e-7 m^4|3.6e-7 m^4⟧
final double C = H / 2.0;                  // ⟦0.03 m|0.03 m⟧

// ⟦两个载荷块，各自从 P_min 到 P_max：先 0..12 kN 循环 2e6 次，再 0..10 kN 循环 8e6 次。|Two blocks, each from P_min to P_max: 0..12 kN for 2e6 cycles, then 0..10 kN for 8e6.⟧
double[][] blocks = { { 12_000.0, 0.0, 2.0e6 }, { 10_000.0, 0.0, 8.0e6 } };

try (Arena arena = Arena.ofConfined()) {
    MemorySegment out = arena.allocate(8);
    MemorySegment ratios = arena.allocate(8L * blocks.length);
    double peakAll = 0.0;

    for (int i = 0; i < blocks.length; i++) {
        double pm = (blocks[i][0] + blocks[i][1]) / 2.0;   // ⟦平均载荷|mean load⟧
        double pa = (blocks[i][0] - blocks[i][1]) / 2.0;   // ⟦交变载荷|alternating load⟧
        final double mm = pm * L, ma = pa * L;             // ⟦根部弯矩|root bending moments⟧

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

// MM_BRACKET_JAVA is the jni frame of the worked example; these two carry the
// same bracket across C and FFM.
const MM_BRACKET_C: &str = r##"#include <stdio.h>
#include <stdlib.h>

#include "rigid_body.h"

/* ⟦每个入口通过一个 f64 和一个 struct Bool 作答：false 答案就是|Every entry answers through one f64 and a struct Bool: a false answer is a⟧
   ⟦硬停止，绝不会留下过期值。第二个参数只是一个地址，因此|hard stop, never a stale value. The second argument is only an address, so⟧
   ⟦`out` 在辅助函数内部读取，位于填充它的调用之后。|`out` is read inside the helper, after the call that filled it.⟧ */
static double checked(struct Bool ok, const double *out)
{
    if (ok._0 == 0) {
        fprintf(stderr, "entry rejected: %s\n", last_error_message());
        exit(1);
    }
    return *out;
}

/* ⟦支架：0.40 m 悬臂梁，截面 20 mm x 60 mm，载荷作用于|The bracket: a 0.40 m cantilever arm with a 20 mm x 60 mm section, loaded at⟧
   ⟦端部。|the tip.⟧ */
const double E = 200.0e9, SY = 600.0e6, SU = 800.0e6;
const double KIC = 50.0e6, SF = 1200.0e6, B = -0.09;
const double L = 0.40, W = 0.02, H = 0.06;
const double I = W * H * H * H / 12.0;     /* ⟦3.6e-7 m^4|3.6e-7 m^4⟧ */
const double C = H / 2.0;                  /* ⟦0.03 m|0.03 m⟧ */

/* ⟦两个载荷块，各自从 P_min 到 P_max：先 0..12 kN 循环 2e6 次，再 0..10 kN|Two blocks, each from P_min to P_max: 0..12 kN for 2e6 cycles, then 0..10 kN⟧
   ⟦循环 8e6 次。|for 8e6.⟧ */
const double blocks[2][3] = { { 12000.0, 0.0, 2.0e6 }, { 10000.0, 0.0, 8.0e6 } };
double ratios[2];
double peak_all = 0.0;
double out = 0.0;

for (int i = 0; i < 2; i++) {
    double pm = (blocks[i][0] + blocks[i][1]) / 2.0;   /* ⟦平均载荷|mean load⟧ */
    double pa = (blocks[i][0] - blocks[i][1]) / 2.0;   /* ⟦交变载荷|alternating load⟧ */
    double mm = pm * L, ma = pa * L;                   /* ⟦根部弯矩|root bending moments⟧ */

    double sm = checked(material_mechanics_beam_bending_stress(mm, C, I, &out), &out);
    double sa = checked(material_mechanics_beam_bending_stress(ma, C, I, &out), &out);
    double peak = sm + sa;
    peak_all = peak > peak_all ? peak : peak_all;

    double vm = checked(material_mechanics_von_mises_stress(peak, 0.0, 0.0, 0.0, 0.0, 0.0, &out), &out);
    double ur = checked(material_mechanics_von_mises_yield_check(vm, SY, &out), &out);
    double sa_eq = checked(material_mechanics_goodman_correction(sa, sm, SU, &out), &out);
    double nf = checked(material_mechanics_basquin_cycles_to_failure(sa_eq, SF, B, &out), &out);
    ratios[i] = blocks[i][2] / nf;

    printf("block %d: sm %.1f sa %.1f peak %.1f MPa, safety %.3f, "
           "saEq %.1f MPa, Nf %.3e, n/Nf %.4f\n",
           i, sm / 1e6, sa / 1e6, peak / 1e6, 1.0 / ur,
           sa_eq / 1e6, nf, blocks[i][2] / nf);
}

double damage = checked(material_mechanics_miners_damage(ratios, 2, &out), &out);
double ki = checked(material_mechanics_ki_edge_crack(peak_all, 2.0e-3, &out), &out);
double kr = checked(material_mechanics_fracture_check(ki, KIC, &out), &out);
double ac = checked(material_mechanics_critical_crack_length(peak_all, KIC, &out), &out);

printf("damage %.3f, K_I %.2f MPa m^0.5 (%.2f of K_IC), a_c %.2f mm\n",
       damage, ki / 1e6, kr, ac * 1e3);"##;

const MM_BRACKET_FFM: &str = r##"// ⟦FFM 不需要 Java 声明，也不需要世界：材料入口是|FFM carries no Java declaration and needs no world: the material entries are⟧
// ⟦纯公式调用，接收 double 和一个输出指针，并返回|pure formula calls that take doubles plus one out pointer and answer a⟧
// ⟦一个单字节 struct Bool。|one-byte struct Bool.⟧
MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);   // ⟦struct Bool|struct Bool⟧
Linker linker = Linker.nativeLinker();

try (Arena arena = Arena.ofConfined()) {
    SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(probeLib), arena);
    MethodHandle supportsFfm = linker.downcallHandle(
            probe.find("abi_supports_ffm").orElseThrow(), FunctionDescriptor.of(BOOL));
    if (((MemorySegment) supportsFfm.invokeExact((SegmentAllocator) arena)).get(JAVA_BYTE, 0) == 0) {
        throw new IllegalStateException("cdylib reports no FFM surface");
    }
    SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(worldLib), arena);

    MethodHandle beamBending = linker.downcallHandle(
            lib.find("material_mechanics_beam_bending_stress").orElseThrow(),
            FunctionDescriptor.of(BOOL, C_DOUBLE, C_DOUBLE, C_DOUBLE, ADDRESS));
    MethodHandle vonMises = linker.downcallHandle(
            lib.find("material_mechanics_von_mises_stress").orElseThrow(),
            FunctionDescriptor.of(BOOL, C_DOUBLE, C_DOUBLE, C_DOUBLE,
                    C_DOUBLE, C_DOUBLE, C_DOUBLE, ADDRESS));
    MethodHandle vonMisesYield = linker.downcallHandle(
            lib.find("material_mechanics_von_mises_yield_check").orElseThrow(),
            FunctionDescriptor.of(BOOL, C_DOUBLE, C_DOUBLE, ADDRESS));
    MethodHandle goodman = linker.downcallHandle(
            lib.find("material_mechanics_goodman_correction").orElseThrow(),
            FunctionDescriptor.of(BOOL, C_DOUBLE, C_DOUBLE, C_DOUBLE, ADDRESS));
    MethodHandle basquinCycles = linker.downcallHandle(
            lib.find("material_mechanics_basquin_cycles_to_failure").orElseThrow(),
            FunctionDescriptor.of(BOOL, C_DOUBLE, C_DOUBLE, C_DOUBLE, ADDRESS));
    MethodHandle miners = linker.downcallHandle(
            lib.find("material_mechanics_miners_damage").orElseThrow(),
            FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, ADDRESS));
    MethodHandle kiEdge = linker.downcallHandle(
            lib.find("material_mechanics_ki_edge_crack").orElseThrow(),
            FunctionDescriptor.of(BOOL, C_DOUBLE, C_DOUBLE, ADDRESS));
    MethodHandle fractureCheck = linker.downcallHandle(
            lib.find("material_mechanics_fracture_check").orElseThrow(),
            FunctionDescriptor.of(BOOL, C_DOUBLE, C_DOUBLE, ADDRESS));
    MethodHandle criticalCrack = linker.downcallHandle(
            lib.find("material_mechanics_critical_crack_length").orElseThrow(),
            FunctionDescriptor.of(BOOL, C_DOUBLE, C_DOUBLE, ADDRESS));

    final double E = 200.0e9, SY = 600.0e6, SU = 800.0e6;
    final double KIC = 50.0e6, SF = 1200.0e6, B = -0.09;
    final double L = 0.40, W = 0.02, H = 0.06;
    final double I = W * H * H * H / 12.0;     // ⟦3.6e-7 m^4|3.6e-7 m^4⟧
    final double C = H / 2.0;                  // ⟦0.03 m|0.03 m⟧

    // ⟦两个载荷块，各自从 P_min 到 P_max：先 0..12 kN 循环 2e6 次，再 0..10 kN 循环 8e6 次。|Two blocks, each from P_min to P_max: 0..12 kN for 2e6 cycles, then 0..10 kN for 8e6.⟧
    double[][] blocks = { { 12_000.0, 0.0, 2.0e6 }, { 10_000.0, 0.0, 8.0e6 } };

    MemorySegment out = arena.allocate(C_DOUBLE);          // ⟦一个 f64，所有入口共用|one f64, all entries⟧
    MemorySegment ratios = arena.allocate(C_DOUBLE, blocks.length);
    double peakAll = 0.0;

    for (int i = 0; i < blocks.length; i++) {
        double pm = (blocks[i][0] + blocks[i][1]) / 2.0;   // ⟦平均载荷|mean load⟧
        double pa = (blocks[i][0] - blocks[i][1]) / 2.0;   // ⟦交变载荷|alternating load⟧
        double mm = pm * L, ma = pa * L;                   // ⟦根部弯矩|root bending moments⟧

        double sm = call((MemorySegment) beamBending.invokeExact(arena, mm, C, I, out), out);
        double sa = call((MemorySegment) beamBending.invokeExact(arena, ma, C, I, out), out);
        double peak = sm + sa;
        peakAll = Math.max(peakAll, peak);

        double vm = call((MemorySegment) vonMises.invokeExact(arena, peak, 0.0, 0.0, 0.0, 0.0, 0.0, out), out);
        double ur = call((MemorySegment) vonMisesYield.invokeExact(arena, vm, SY, out), out);
        double saEq = call((MemorySegment) goodman.invokeExact(arena, sa, sm, SU, out), out);
        double nf = call((MemorySegment) basquinCycles.invokeExact(arena, saEq, SF, B, out), out);
        ratios.setAtIndex(C_DOUBLE, i, blocks[i][2] / nf);

        System.out.printf("block %d: sm %.1f sa %.1f peak %.1f MPa, safety %.3f, "
                        + "saEq %.1f MPa, Nf %.3e, n/Nf %.4f%n",
                i, sm / 1e6, sa / 1e6, peak / 1e6, 1.0 / ur,
                saEq / 1e6, nf, blocks[i][2] / nf);
    }

    double damage = call((MemorySegment) miners.invokeExact(arena, ratios, blocks.length, out), out);
    double ki = call((MemorySegment) kiEdge.invokeExact(arena, peakAll, 2.0e-3, out), out);
    double kr = call((MemorySegment) fractureCheck.invokeExact(arena, ki, KIC, out), out);
    double ac = call((MemorySegment) criticalCrack.invokeExact(arena, peakAll, KIC, out), out);

    System.out.printf("damage %.3f, K_I %.2f MPa m^0.5 (%.2f of K_IC), a_c %.2f mm%n",
            damage, ki / 1e6, kr, ac * 1e3);
}

static double call(MemorySegment answer, MemorySegment out) {
    if (answer.get(JAVA_BYTE, 0L) == 0) throw new IllegalStateException("entry rejected");
    return out.get(C_DOUBLE, 0L);
}"##;

const MM_BRACKET_RUST: &str = r##"// ⟦Rust 宿主版本的支架。这些入口不需要世界：C 符号是|The bracket from a Rust host. These entries take no world: the C symbols are⟧
// ⟦纯公式调用，false 的 Bool 就是全部的失败通道。|pure formula calls, and a false Bool is the whole failure channel.⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct Bool {
    _0: u8,
}

unsafe extern "C" {
    fn material_mechanics_beam_bending_stress(
        bending_moment: f64,
        distance_from_neutral_axis: f64,
        area_moment_of_inertia: f64,
        out: *mut f64,
    ) -> Bool;
    fn material_mechanics_von_mises_stress(
        sx: f64,
        sy: f64,
        sz: f64,
        txy: f64,
        tyz: f64,
        tzx: f64,
        out: *mut f64,
    ) -> Bool;
    fn material_mechanics_von_mises_yield_check(
        von_mises_stress: f64,
        yield_stress: f64,
        out: *mut f64,
    ) -> Bool;
    fn material_mechanics_goodman_correction(
        stress_amplitude: f64,
        mean_stress: f64,
        ultimate_tensile: f64,
        out: *mut f64,
    ) -> Bool;
    fn material_mechanics_basquin_cycles_to_failure(
        stress_amplitude: f64,
        fatigue_strength_coefficient: f64,
        fatigue_exponent: f64,
        out: *mut f64,
    ) -> Bool;
    fn material_mechanics_miners_damage(ratios: *const f64, count: u32, out: *mut f64) -> Bool;
    fn material_mechanics_ki_edge_crack(stress: f64, crack_length: f64, out: *mut f64) -> Bool;
    fn material_mechanics_fracture_check(
        stress_intensity: f64,
        fracture_toughness: f64,
        out: *mut f64,
    ) -> Bool;
    fn material_mechanics_critical_crack_length(
        stress: f64,
        fracture_toughness: f64,
        out: *mut f64,
    ) -> Bool;
    fn last_error_code() -> u32;
}

// ⟦false 答案就是硬停止，绝不会留下过期值。该槽位在写入它的|A false answer is a hard stop, never a stale value. The slot is read right⟧
// ⟦调用之后立即读取，赶在下一个入口覆盖它之前。|after the call that wrote it, before the next entry can overwrite it.⟧
fn checked(ok: Bool, out: f64) -> f64 {
    if ok._0 == 0 {
        panic!("entry rejected: {}", unsafe { last_error_code() });
    }
    out
}

fn main() {
    unsafe {
        // ⟦支架：0.40 m 悬臂梁，截面 20 mm x 60 mm，|The bracket: a 0.40 m cantilever arm with a 20 mm x 60 mm section,⟧
        // ⟦载荷作用于端部。|loaded at the tip.⟧
        let (e, sy, su) = (200.0e9, 600.0e6, 800.0e6);
        let (kic, sf, b) = (50.0e6, 1200.0e6, -0.09);
        let (l, w, h) = (0.40, 0.02, 0.06);
        let inertia = w * h * h * h / 12.0; // ⟦3.6e-7 m^4|3.6e-7 m^4⟧
        let c = h / 2.0; // ⟦0.03 m|0.03 m⟧

        // ⟦两个载荷块，各自从 P_min 到 P_max：先 0..12 kN 循环 2e6 次，再|Two blocks, each from P_min to P_max: 0..12 kN for 2e6 cycles, then⟧
        // ⟦0..10 kN 循环 8e6 次。|0..10 kN for 8e6.⟧
        let blocks = [[12_000.0, 0.0, 2.0e6], [10_000.0, 0.0, 8.0e6]];
        let mut ratios = [0.0f64; 2];
        let mut peak_all = 0.0f64;
        let mut out = 0.0f64;

        for (i, block) in blocks.iter().enumerate() {
            let pm = (block[0] + block[1]) / 2.0; // ⟦平均载荷|mean load⟧
            let pa = (block[0] - block[1]) / 2.0; // ⟦交变载荷|alternating load⟧
            let mm = pm * l;
            let ma = pa * l; // ⟦根部弯矩|root bending moments⟧

            let sm = checked(
                material_mechanics_beam_bending_stress(mm, c, inertia, &mut out),
                out,
            );
            let sa = checked(
                material_mechanics_beam_bending_stress(ma, c, inertia, &mut out),
                out,
            );
            let peak = sm + sa;
            peak_all = peak_all.max(peak);

            let vm = checked(
                material_mechanics_von_mises_stress(peak, 0.0, 0.0, 0.0, 0.0, 0.0, &mut out),
                out,
            );
            let ur = checked(
                material_mechanics_von_mises_yield_check(vm, sy, &mut out),
                out,
            );
            let sa_eq = checked(
                material_mechanics_goodman_correction(sa, sm, su, &mut out),
                out,
            );
            let nf = checked(
                material_mechanics_basquin_cycles_to_failure(sa_eq, sf, b, &mut out),
                out,
            );
            ratios[i] = block[2] / nf;

            println!(
                "block {}: sm {:.1} sa {:.1} peak {:.1} MPa, safety {:.3}, saEq {:.1} MPa, Nf {:.3e}, n/Nf {:.4}",
                i,
                sm / 1e6,
                sa / 1e6,
                peak / 1e6,
                1.0 / ur,
                sa_eq / 1e6,
                nf,
                block[2] / nf,
            );
        }

        let damage = checked(
            material_mechanics_miners_damage(ratios.as_ptr(), ratios.len() as u32, &mut out),
            out,
        );
        let ki = checked(
            material_mechanics_ki_edge_crack(peak_all, 2.0e-3, &mut out),
            out,
        );
        let kr = checked(
            material_mechanics_fracture_check(ki, kic, &mut out),
            out,
        );
        let ac = checked(
            material_mechanics_critical_crack_length(peak_all, kic, &mut out),
            out,
        );

        println!(
            "damage {:.3}, K_I {:.2} MPa m^0.5 ({:.2} of K_IC), a_c {:.2} mm",
            damage,
            ki / 1e6,
            kr,
            ac * 1e3,
        );
    }
}
// ⟦构建：cargo build --release -p mps-jni|build: cargo build --release -p mps-jni⟧
//        ⟦rustc bracket.rs --edition 2024 -L target/release -lmps|rustc bracket.rs --edition 2024 -L target/release -lmps⟧"##;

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
            div { class: "page-index", "T·10" }
        }

            // ── Intro + 1. Model and inputs ─────────────────────────────
            div { class: "section-card",
                p { class: "p-lead", { t!("mm-intro") } }
                h2 { class: "section-heading", { t!("mm-s1-title") } }
                p { class: "p-muted", { t!("mm-s1-p1") } }
                p { class: "p-muted", { t!("mm-s1-p2") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(MM_ABI_C) } } }
                }
                p { class: "p-muted", { t!("mm-s1-p3") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(MM_ABI_JAVA) } } }
                }
            }

            // ── 2. Stress and strain ────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("mm-s2-title") } }
                p { class: "p-lead", { t!("mm-s2-p1") } }
                p { class: "p-muted", { t!("mm-s2-p2") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(MM_STRAIN_JAVA) } } }
                }
                p { class: "p-muted", { t!("mm-s2-p3") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(MM_STRAIN_RUST) } } }
                }
            }

            // ── 3. Yield and safety factor ──────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("mm-s3-title") } }
                p { class: "p-lead", { t!("mm-s3-p1") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(MM_YIELD_JAVA) } } }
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
                    pre { code { { crate::code_loc::loc(MM_FATIGUE_JAVA) } } }
                }
                p { class: "p-muted", { t!("mm-s4-p3") } }
                p { class: "p-muted", { t!("mm-s4-p4") } }
            }

            // ── 5. Fracture ---------------------------------------------
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("mm-s5-title") } }
                p { class: "p-lead", { t!("mm-s5-p1") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(MM_FRACTURE_JAVA) } } }
                }
                p { class: "p-muted", { t!("mm-s5-p2") } }
                p { class: "p-muted", { t!("mm-s5-p3") } }
            }

            // ── 6. Worked example ---------------------------------------
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("mm-s6-title") } }
                p { class: "p-lead", { t!("mm-s6-p1") } }
                p { class: "p-muted", { t!("mm-s6-p2") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(MM_BRACKET_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(MM_BRACKET_JAVA) } } }
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(MM_BRACKET_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(MM_BRACKET_RUST) } } }
                }
                p { class: "p-muted", { t!("mm-s6-p3") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(MM_OUTPUT) } } }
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
