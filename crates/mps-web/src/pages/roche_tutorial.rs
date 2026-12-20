use dioxus::prelude::*;
use dioxus_i18n::t;

// The snippets stay in module-level constants: a literal inside `rsx!` is parsed
// as a format string, so a C or Java brace would start an interpolation. Every
// C name below is a published entry of the generated headers (`rigid_body.h`
// for the core half, `cosmos.h` for the space half), and every Java name is a
// published entry of `MPSNative` (mps-jni).
//
// The two C halves are separate programs on purpose: both published headers
// typedef struct Bool, so one translation unit cannot include both. The JVM
// surfaces do not have that constraint, so the JNI and FFM variants do the whole
// hand-off in one process.

const RO_S1_C: &str = r##"// ⟦公式层：一次调用，两个输出指针。头文件：rigid_body.h。|The formula half: one call, two out-pointers. Header: rigid_body.h.⟧
#include <stdio.h>
#include "rigid_body.h"              // ⟦同时公开 G（6.67430e-11）|also publishes G (6.67430e-11)⟧

#define MARS_RADIUS 3396190.0        // ⟦MARS_EQ_RADIUS，单位米|MARS_EQ_RADIUS, metres⟧
#define MARS_GM     4.282837362e13   // ⟦MARS_GM，m^3 / s^2|MARS_GM, m^3 / s^2⟧

// ⟦主天体的平均密度，即 cosmos_roche_limit_for 从已注册中心天体的|The primary's mean density, the same ratio cosmos_roche_limit_for derives⟧
// ⟦equatorial_radius 和 gm 推导出的同一比值。|from the registered central body's equatorial_radius and gm.⟧
double mars_volume = (4.0 / 3.0) * 3.141592653589793 *
        MARS_RADIUS * MARS_RADIUS * MARS_RADIUS;
double mars_density = (MARS_GM / G) / mars_volume;      // ⟦3910.8 kg/m^3|3910.8 kg/m^3⟧

double fluid = 0.0, rigid = 0.0;
struct Bool ok = astrophysics_roche_limit(MARS_RADIUS, mars_density,
                                          500.0,       // ⟦彗星密度，kg/m^3|comet density, kg/m^3⟧
                                          &fluid, &rigid);
if (!ok._0) {
    // ⟦last_error_code() 在参数为非有限值或|last_error_code() is ERR_INVALID_ARGUMENT (2) for a non-finite or⟧
    // ⟦非正值时为 ERR_INVALID_ARGUMENT (2)，在输出指针为空时为 ERR_NULL_POINTER (1)。|non-positive argument, ERR_NULL_POINTER (1) for a null out-pointer.⟧
}
// ⟦fluid = 2.44 * R * (rho_p / rho_s)^(1/3) = 1.6449e7 m|fluid = 2.44 * R * (rho_p / rho_s)^(1/3) = 1.6449e7 m⟧
// ⟦rigid = 1.26 * R * (rho_p / rho_s)^(1/3) = 8.4943e6 m|rigid = 1.26 * R * (rho_p / rho_s)^(1/3) = 8.4943e6 m⟧
printf("fluid %.4e m, rigid %.4e m\n", fluid, rigid);"##;

const RO_S2_C: &str = r##"// ⟦空间层：火星位于原点，一颗彗星在偏心轨道上，并且|The space half: Mars at the origin, a comet on an eccentric orbit, and the⟧
// ⟦报告在每个步骤留下的位姿处求值。头文件：仅 cosmos.h。|report evaluated at the pose each step leaves behind. Header: cosmos.h only.⟧
#include <math.h>
#include <stdio.h>
#include "cosmos.h"

#define DT 1.0
// ⟦dt、求解器迭代次数、ccd 子步数、2 = Yoshida4、verlet 子步数、软化|dt, solver iterations, ccd substeps, 2 = Yoshida4, verlet substeps, softening⟧
struct CosmosWorld *space = cosmos_world_create(DT, 8, 0, 2, 1, 0.0);
if (!space) return 1;

// ⟦5 是内置表中的火星。中心天体提供半径和 GM，|5 is Mars in the built-in table. The central body supplies the radius and GM⟧
// ⟦供报告读取；天体源则安装其引力场。|the report reads; the celestial source installs its gravity field.⟧
if (!cosmos_world_set_central_body(space, 5)) return 1;
if (cosmos_world_add_celestial(space, 5, 0) < 0) return 1;

// ⟦远心点 2.0e7 m，切向速度 1270 m/s：vis-viva 给出 a = 1.6041e7 m，|Apoapsis 2.0e7 m with 1270 m/s tangential: vis-viva gives a = 1.6041e7 m,⟧
// ⟦e = 0.2468，近心点 1.2082e7 m，周期 61682 s。|e = 0.2468, periapsis 1.2082e7 m and a period of 61682 s.⟧
uint64_t comet = cosmos_world_insert_body(space,
        cosmos_satellite_builder(1.6755e13,          // ⟦质量，kg|mass, kg⟧
                                 2.0e7, 0.0, 0.0,     // ⟦位置，m|position, m⟧
                                 0.0, 1270.0, 0.0,    // ⟦速度，m/s|velocity, m/s⟧
                                 2000.0));           // ⟦半径，m|radius, m⟧
if (comet == 0) return 1;                             // ⟦0 永远不是真实句柄|0 is never a real handle⟧

struct RocheLimitReport report;
for (;;) {
    if (cosmos_roche_limit_for(space, comet, 500.0, &report) != 0) return 1;
    if (report.inside_fluid_limit._0) break;          // ⟦穿越的那一帧|the crossing frame⟧
    if (cosmos_world_step(space, DT) < 0) return 1;   // ⟦< 0 = 跳过的步骤|< 0 = skipped step⟧
}

struct Vec3 p;
if (cosmos_body_translation_out(space, comet, &p) != 1) return 1;
printf("crossed at %.4e m: fluid %.4e m, rigid %.4e m, inside rigid %d\n",
       sqrt(p.x * p.x + p.y * p.y + p.z * p.z),
       report.fluid_roche_limit, report.rigid_roche_limit,
       report.inside_rigid_limit._0);"##;

const RO_S4_C: &str = r##"// ⟦核心层：DEM 颗粒云就是彗星，而核心唯一能持有的场|The core half: a DEM cloud is the comet, and the only field core can hold is⟧
// ⟦是一个恒定加速度。头文件：仅 rigid_body.h。|one constant acceleration. Header: rigid_body.h only.⟧
#include <stdio.h>
#include "rigid_body.h"

#define R_COMET  2000.0     // ⟦米|metres⟧
#define N_GRAINS 2109       // ⟦2000 m 内、间距 250 m 的 17^3 个晶格单元|17^3 lattice cells inside 2000 m at 250 m spacing⟧

// ⟦穿越半径处火星的引力场，GM / r^2 = 0.1583 m/s^2，指向 -x。|Mars's field at the crossing radius, GM / r^2 = 0.1583 m/s^2 toward -x.⟧
struct WorldHandle *world = world_create((struct Vec3){ -0.1583, 0.0, 0.0 });

uint32_t comet = granular_create(world,
        (struct Vec3){ -0.1583, 0.0, 0.0 },   // ⟦每个颗粒都使用同一个加速度|one acceleration for every grain⟧
        120.0,                                // ⟦particle_radius，接触半径|particle_radius, the contact radius⟧
        1.0e9,                                // ⟦normal_stiffness，N/m|normal_stiffness, N/m⟧
        2.0e6,                                // ⟦normal_damping，N*s/m|normal_damping, N*s/m⟧
        0.6,                                  // ⟦friction，库仑上限|friction, the Coulomb cap⟧
        0.3);                                 // ⟦tangential_damping，0..1|tangential_damping, 0..1⟧
if (comet == UINT32_MAX) return 1;            // ⟦密集 id 的哨兵值|the dense-id sentinel⟧

// ⟦2109 个颗粒，每个 1.6755e13 / 2109 = 7.945e9 kg。交接速度是|2109 grains of 1.6755e13 / 2109 = 7.945e9 kg each. The hand-off velocity is⟧
// ⟦潮汐加速度乘以一小时的时间窗口，与偏移量成线性关系：|the tide's acceleration times a one-hour window, linear in the offset:⟧
// ⟦外缘处 dv = 0.1386 m/s，朝向火星的一侧为负。|dv = 0.1386 m/s at the outer edge, negative on the side facing Mars.⟧
for (int ix = -8; ix <= 8; ++ix)
    for (int iy = -8; iy <= 8; ++iy)
        for (int iz = -8; iz <= 8; ++iz) {
            if (ix * ix + iy * iy + iz * iz > 64) continue;   // ⟦(8 * 250 m)^2|(8 * 250 m)^2⟧
            double x = 250.0 * ix, y = 250.0 * iy, z = 250.0 * iz;
            double dv = 0.1386 * (x / R_COMET);
            if (granular_add_particle(world, comet, x, y, z,
                    dv, 0.0, 0.0,       // ⟦质心参考系，仅潮汐|the barycentric frame, tide only⟧
                    7.945e9,            // ⟦颗粒质量，kg|grain mass, kg⟧
                    120.0)              // ⟦颗粒半径，m|grain radius, m⟧
                    == UINT32_MAX) return 1;
        }

// ⟦granular_step 是手动子步循环；world_step 也会推进同一个刚体，|granular_step is the manual substep loop; world_step ticks the same body too,⟧
// ⟦所以同一帧里两者都做会让颗粒云前进两次。|so doing both in one frame would advance the cloud twice.⟧
for (int frame = 0; frame < 7200; ++frame)
    if (!granular_step(world, comet, 0.5)._0) return 1;   // ⟦一小时|one hour⟧"##;

const RO_S4_COUNT_C: &str = r##"// ⟦计数，承接上面的代码块。ABI 统计的是颗粒而非碎片，|The count, continuing the block above. The ABI counts grains, not fragments,⟧
// ⟦并且没有聚类入口：一个颗粒就是本页的碎片，任何|and there is no clustering entry: a grain is this page's fragment, and any⟧
// ⟦更大的分组都是调用方自己对位置的解读。|larger grouping is the caller's own reading of the positions.⟧
uint32_t grains = granular_particle_count(world, comet);   // ⟦2109|2109⟧
if (grains == UINT32_MAX) return 1;                        // ⟦未知 id|unknown id⟧

// ⟦两阶段读取：容量为 0 时不写入任何内容，但仍返回真实总数。|Two-stage read: capacity 0 writes nothing and still answers the real total.⟧
uint32_t total = granular_read_particles(world, comet, NULL, NULL, 0);
static struct Vec3 pos[N_GRAINS];
if (granular_read_particles(world, comet, pos, NULL, grains) != total) return 1;

// ⟦求质心，这样均匀重力的平移就会在测试中消去。|The centroid, so the uniform gravity's translation drops out of the test.⟧
struct Vec3 c = { 0.0, 0.0, 0.0 };
for (uint32_t i = 0; i < total; ++i) {
    c.x += pos[i].x; c.y += pos[i].y; c.z += pos[i].z;
}
c.x /= (double) total; c.y /= (double) total; c.z /= (double) total;

// ⟦碎片：脱离彗星原始轮廓的颗粒。|Fragments: the grains that left the comet's original outline.⟧
uint32_t fragments = 0;
for (uint32_t i = 0; i < total; ++i) {
    double dx = pos[i].x - c.x, dy = pos[i].y - c.y, dz = pos[i].z - c.z;
    if (dx * dx + dy * dy + dz * dz > R_COMET * R_COMET) ++fragments;
}
printf("%u grains, %u outside the original outline after one hour\n",
       total, fragments);"##;

const RO_MAIN_C: &str = r##"// ⟦交接的核心层部分，单个翻译单元，仅使用 rigid_body.h。|The core half of the hand-off, one translation unit, rigid_body.h only.⟧
// ⟦空间层部分打印了这些数字；两个头文件都 typedef struct Bool，|The cosmos half printed these numbers; the two headers typedef struct Bool⟧
// ⟦因此 C 宿主无法把两部分放进同一个文件。|as well, so a C host cannot put both halves in one file.⟧
#include <stdio.h>
#include "rigid_body.h"

int main(void) {
    const double g_local = 0.1583;   // ⟦1.6449e7 m 处的 GM / r^2，m/s^2|GM / r^2 at 1.6449e7 m, m/s^2⟧
    const double dv_edge = 0.1386;   // ⟦潮汐 * 3600 s，2 km 边缘处的 m/s|tide * 3600 s, m/s at the 2 km edge⟧

    struct WorldHandle *world = world_create((struct Vec3){ -g_local, 0.0, 0.0 });
    uint32_t comet = granular_create(world, (struct Vec3){ -g_local, 0.0, 0.0 },
            120.0, 1.0e9, 2.0e6, 0.6, 0.3);
    if (comet == UINT32_MAX) return 1;

    // ⟦近侧的第一个颗粒承受完整的潮汐拉伸。|The first grain on the near side carries the full tidal stretch.⟧
    if (granular_add_particle(world, comet, -2000.0, 0.0, 0.0,
            -dv_edge, 0.0, 0.0, 7.945e9, 120.0) == UINT32_MAX) return 1;

    // ⟦交接计数：彗星变成了这么多块。|The hand-off count: the comet became this many pieces.⟧
    uint32_t grains = granular_particle_count(world, comet);
    printf("%u grains after the hand-off\n", grains);
    world_destroy(world);
    return 0;
}"##;

const RO_MAIN_JNI: &str = r##"// ⟦RocheJni.java —— 一个进程里的两个世界：mps-jni cdylib 同时携带|RocheJni.java -- both worlds in one process: the mps-jni cdylib carries the⟧
// ⟦cosmos 和 core 的入口，因此这一侧不存在头文件冲突。|cosmos and the core entries, so no header collision exists on this side.⟧
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class RocheJni {
    public static void main(String[] args) {
        try (Arena arena = Arena.ofConfined()) {
            long space = cosmosWorldCreate(1.0, 8, 0, 2, 1, 0.0);   // ⟦Yoshida4|Yoshida4⟧
            if (space < 0) throw new IllegalStateException("cosmosWorldCreate");
            if (!cosmosWorldSetCentralBody(space, 5))                  // ⟦火星|Mars⟧
                throw new IllegalStateException("central body");
            if (cosmosWorldAddCelestial(space, 5, 0) < 0)
                throw new IllegalStateException("celestial");

            long comet = cosmosWorldInsertBody(space, cosmosSatelliteBuilder(
                    1.6755e13, 2.0e7, 0, 0, 0, 1270.0, 0, 2000.0));
            if (comet < 0) throw new IllegalStateException("insertBody");

            // ⟦RocheLimitReport 为 24 字节：2 个 double，然后是 2 个单字节 Bool。|RocheLimitReport is 24 bytes: 2 doubles, then 2 one-byte Bools.⟧
            MemorySegment report = arena.allocate(24);
            while (true) {
                if (cosmosRocheLimitFor(space, comet, 500.0, report.address()) != 0)
                    throw new IllegalStateException("rocheLimitFor: " + abiLastErrorCode());
                if (report.get(ValueLayout.JAVA_BYTE, 16) != 0) break;  // ⟦inside_fluid_limit|inside_fluid_limit⟧
                if (cosmosWorldStep(space, 1.0) < 0) throw new IllegalStateException("step");
            }
            System.out.printf("fluid %.4e m, rigid %.4e m%n",
                    report.get(ValueLayout.JAVA_DOUBLE, 0),
                    report.get(ValueLayout.JAVA_DOUBLE, 8));

            // ⟦交接：同样的数字，第二个世界，没有共享指针。|Hand-off: the same numbers, a second world, no shared pointer.⟧
            long world = worldCreate(-0.1583, 0, 0);
            long created = softGranularCreate(world, -0.1583, 0, 0,
                    120.0, 1.0e9, 2.0e6, 0.6, 0.3);
            if (created < 0) throw new IllegalStateException("granular: " + abiLastErrorCode());
            int cloud = (int) created;      // ⟦softGranular* 入口接收 int id|the softGranular* entries take an int id⟧

            softGranularAddParticle(world, cloud, -2000.0, 0, 0, -0.1386, 0, 0, 7.945e9, 120.0);
            long grains = softGranularParticleCount(world, cloud);
            System.out.printf("%d grains after the hand-off%n", grains);

            worldDestroy(world);
            cosmosWorldDestroy(space);
        }
    }
}"##;

const RO_MAIN_FFM: &str = r##"// ⟦RocheFfm.java —— 没有 JNI 包装的同一交接：Linker、SymbolLookup|RocheFfm.java -- the same hand-off with no JNI wrapper: Linker, SymbolLookup⟧
// ⟦和 MemorySegment，并在首次调用前探测 abi_supports_ffm()。|and MemorySegment, with abi_supports_ffm() probed before the first call.⟧
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.MemoryLayout;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.SymbolLookup;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

public final class RocheFfm {
    private static final Linker LINKER = Linker.nativeLinker();

    private static final MemoryLayout VEC3 = MemoryLayout.structLayout(
            JAVA_DOUBLE.withName("x"), JAVA_DOUBLE.withName("y"), JAVA_DOUBLE.withName("z"));

    // ⟦struct RocheLimitReport：f64、f64、Bool(u8)、Bool(u8)，六个字节的填充。|struct RocheLimitReport: f64, f64, Bool(u8), Bool(u8), six bytes padding.⟧
    private static final MemoryLayout REPORT = MemoryLayout.structLayout(
            JAVA_DOUBLE.withName("fluid_roche_limit"),
            JAVA_DOUBLE.withName("rigid_roche_limit"),
            JAVA_BYTE.withName("inside_fluid_limit"),
            JAVA_BYTE.withName("inside_rigid_limit"),
            MemoryLayout.paddingLayout(6));

    private static MethodHandle fn(SymbolLookup lib, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(), fd);
    }

    public static void main(String[] args) throws Throwable {
        try (Arena arena = Arena.ofConfined()) {
            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(args[0]), arena);

            // ⟦先探测：struct Bool 是一个字节。|Probe first: struct Bool is one byte.⟧
            MethodHandle supports = fn(lib, "abi_supports_ffm", FunctionDescriptor.of(JAVA_BYTE));
            if ((byte) supports.invokeExact() != 1)
                throw new IllegalStateException("no FFM surface in " + args[0]);

            MethodHandle cosmosWorldCreate = fn(lib, "cosmos_world_create",
                    FunctionDescriptor.of(ADDRESS, JAVA_DOUBLE, JAVA_INT, JAVA_INT,
                            JAVA_INT, JAVA_INT, JAVA_DOUBLE));
            MethodHandle setCentral = fn(lib, "cosmos_world_set_central_body",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT));
            MethodHandle addCelestial = fn(lib, "cosmos_world_add_celestial",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, JAVA_INT));
            MethodHandle satelliteBuilder = fn(lib, "cosmos_satellite_builder",
                    FunctionDescriptor.of(ADDRESS, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE));
            MethodHandle insertBody = fn(lib, "cosmos_world_insert_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle roche = fn(lib, "cosmos_roche_limit_for",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG, JAVA_DOUBLE, ADDRESS));
            MethodHandle cosmosStep = fn(lib, "cosmos_world_step",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_DOUBLE));

            MemorySegment space = (MemorySegment) cosmosWorldCreate.invokeExact(
                    1.0, 8, 0, 2, 1, 0.0);
            if (space.address() == 0) throw new IllegalStateException("cosmos_world_create");
            if ((byte) setCentral.invokeExact(space, 5) != 1)
                throw new IllegalStateException("central body");
            if ((int) addCelestial.invokeExact(space, 5, 0) < 0)
                throw new IllegalStateException("celestial");

            // ⟦刚体句柄是打包的 u64，而不是 builder 的地址。|The body handle is the packed u64, not the builder address.⟧
            long comet = (long) insertBody.invokeExact(space,
                    (MemorySegment) satelliteBuilder.invokeExact(1.6755e13,
                            2.0e7, 0.0, 0.0, 0.0, 1270.0, 0.0, 2000.0));
            if (comet == 0) throw new IllegalStateException("insertBody");

            MemorySegment report = arena.allocate(REPORT);
            while (true) {
                if ((int) roche.invokeExact(space, comet, 500.0, report) != 0)
                    throw new IllegalStateException("cosmos_roche_limit_for");
                if (report.get(JAVA_BYTE, 16) != 0) break;     // ⟦inside_fluid_limit|inside_fluid_limit⟧
                if ((int) cosmosStep.invokeExact(space, 1.0) < 0)
                    throw new IllegalStateException("cosmos_world_step");
            }
            System.out.printf("fluid %.4e m, rigid %.4e m%n",
                    report.get(JAVA_DOUBLE, 0), report.get(JAVA_DOUBLE, 8));

            // ⟦核心层部分，同一个库、同一个进程：只有数字。|The core half, same library, same process: numbers only.⟧
            MethodHandle worldCreate = fn(lib, "world_create",
                    FunctionDescriptor.of(ADDRESS, VEC3));
            MethodHandle granularCreate = fn(lib, "granular_create",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, VEC3, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE));
            MethodHandle addGrain = fn(lib, "granular_add_particle",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE));
            MethodHandle countGrains = fn(lib, "granular_particle_count",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT));

            MemorySegment gravity = arena.allocate(VEC3);
            gravity.set(JAVA_DOUBLE, 0, -0.1583);
            gravity.set(JAVA_DOUBLE, 8, 0.0);
            gravity.set(JAVA_DOUBLE, 16, 0.0);
            MemorySegment world = (MemorySegment) worldCreate.invokeExact(gravity);
            int cloud = (int) granularCreate.invokeExact(world, gravity,
                    120.0, 1.0e9, 2.0e6, 0.6, 0.3);
            if (cloud == -1) throw new IllegalStateException("granular_create");
            addGrain.invokeExact(world, cloud, -2000.0, 0.0, 0.0,
                    -0.1386, 0.0, 0.0, 7.945e9, 120.0);
            System.out.println((int) countGrains.invokeExact(world, cloud)
                    + " grains after the hand-off");
        }
    }
}"##;

const RO_MAIN_RUST: &str = r##"// ⟦roche_handoff.rs —— 一个进程中的两部分。Rust 不包含任何一个头文件，|roche_handoff.rs - both halves in one process. Rust includes neither header,⟧
// ⟦所以不存在 typedef 冲突：一个 struct Vec3 和一个单字节 Bool 就是|so there is no typedef collision: one struct Vec3 and one one-byte Bool are⟧
// ⟦全部共享词汇，宿主声明两个库的入口。|the whole shared vocabulary, and the host declares both libraries' entries.⟧
//
// ⟦构建：cargo build --release -p mps-jni|Build: cargo build --release -p mps-jni⟧
//        ⟦rustc roche_handoff.rs --edition 2024 -L target/release -lmps|rustc roche_handoff.rs --edition 2024 -L target/release -lmps⟧

#[derive(Clone, Copy)]
#[repr(C)]
struct Vec3 {
    x: f64,
    y: f64,
    z: f64,
}

// ⟦rigid_body.h 和 cosmos.h 都把 struct Bool 定义为单个 uint8_t；在 Rust 中|rigid_body.h and cosmos.h both typedef struct Bool as one uint8_t; in Rust⟧
// ⟦宿主只声明一次，两个库看到相同的布局。|the host declares it once and both libraries see the same layout.⟧
#[derive(Clone, Copy)]
#[repr(C)]
struct Bool(u8);

// ⟦struct RocheLimitReport：两个 double，然后两个单字节 Bool；repr(C)|struct RocheLimitReport: two doubles, then two one-byte Bools; repr(C)⟧
// ⟦保留 C 布局具有的六个字节尾部填充。|keeps the six bytes of tail padding the C layout has.⟧
#[repr(C)]
struct RocheLimitReport {
    fluid_roche_limit: f64,
    rigid_roche_limit: f64,
    inside_fluid_limit: Bool,
    inside_rigid_limit: Bool,
}

#[repr(C)]
struct CosmosWorld {
    _opaque: [u8; 0],
}

#[repr(C)]
struct CosmosRigidBodyBuilder {
    _opaque: [u8; 0],
}

#[repr(C)]
struct WorldHandle {
    _opaque: [u8; 0],
}

unsafe extern "C" {
    // ⟦cosmos.h：接近轨道与报告。|cosmos.h: the approach orbit and the report.⟧
    fn cosmos_world_create(dt: f64, solver_iterations: u32, ccd_substeps: u32,
                           orbit_integration: u32, verlet_substeps: u32,
                           n_body_softening_sq: f64) -> *mut CosmosWorld;
    fn cosmos_world_set_central_body(world: *mut CosmosWorld, id: i32) -> u8;
    fn cosmos_world_add_celestial(world: *mut CosmosWorld, celestial_id: i32,
                                  max_sh_degree: u32) -> i32;
    fn cosmos_satellite_builder(mass: f64, px: f64, py: f64, pz: f64,
                                vx: f64, vy: f64, vz: f64,
                                radius: f64) -> *mut CosmosRigidBodyBuilder;
    fn cosmos_world_insert_body(world: *mut CosmosWorld,
                                builder: *mut CosmosRigidBodyBuilder) -> u64;
    fn cosmos_roche_limit_for(world: *const CosmosWorld, body: u64,
                              secondary_density: f64,
                              out: *mut RocheLimitReport) -> u32;
    fn cosmos_world_step(world: *mut CosmosWorld, dt: f64) -> i32;
    fn cosmos_body_translation_out(world: *const CosmosWorld, body: u64, out: *mut Vec3) -> i32;
    fn cosmos_world_destroy(world: *mut CosmosWorld);

    // ⟦rigid_body.h：核心层部分，一个单颗粒的颗粒云。|rigid_body.h: the core half, a granular cloud of one grain.⟧
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn granular_create(world: *mut WorldHandle, gravity: Vec3, particle_radius: f64,
                       normal_stiffness: f64, normal_damping: f64, friction: f64,
                       tangential_damping: f64) -> u32;
    fn granular_add_particle(world: *mut WorldHandle, id: u32, x: f64, y: f64, z: f64,
                             vx: f64, vy: f64, vz: f64, mass: f64, radius: f64) -> u32;
    fn granular_particle_count(world: *const WorldHandle, id: u32) -> u32;
    fn world_destroy(world: *mut WorldHandle);
}

fn main() {
    unsafe {
        // ⟦空间层：火星位于原点，一颗彗星在偏心轨道上。|The cosmos half: Mars at the origin, a comet on an eccentric orbit.⟧
        let space = cosmos_world_create(1.0, 8, 0, 2, 1, 0.0);
        if space.is_null() {
            panic!("cosmos_world_create");
        }
        if cosmos_world_set_central_body(space, 5) == 0 {        // ⟦5 是火星|5 is Mars⟧
            panic!("central body");
        }
        if cosmos_world_add_celestial(space, 5, 0) < 0 {
            panic!("celestial");
        }

        let comet = cosmos_world_insert_body(space, cosmos_satellite_builder(
            1.6755e13, 2.0e7, 0.0, 0.0, 0.0, 1270.0, 0.0, 2000.0));
        if comet == 0 {
            panic!("comet");
        }

        let mut report = RocheLimitReport {
            fluid_roche_limit: 0.0,
            rigid_roche_limit: 0.0,
            inside_fluid_limit: Bool(0),
            inside_rigid_limit: Bool(0),
        };
        loop {
            if cosmos_roche_limit_for(space, comet, 500.0, &mut report) != 0 {
                panic!("cosmos_roche_limit_for");
            }
            if report.inside_fluid_limit.0 != 0 {
                break;                                          // ⟦穿越的那一帧|the crossing frame⟧
            }
            if cosmos_world_step(space, 1.0) < 0 {
                panic!("step");
            }
        }

        let mut p = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
        if cosmos_body_translation_out(space, comet, &mut p) != 1 {
            panic!("translation");
        }
        println!("crossed at {:.4e} m: fluid {:.4e} m, rigid {:.4e} m, inside rigid {}",
                 (p.x * p.x + p.y * p.y + p.z * p.z).sqrt(),
                 report.fluid_roche_limit, report.rigid_roche_limit,
                 report.inside_rigid_limit.0);
        cosmos_world_destroy(space);

        // ⟦核心层：同样的数字，第二个世界，没有共享指针。|The core half: the same numbers, a second world, no shared pointer.⟧
        let gravity = Vec3 { x: -0.1583, y: 0.0, z: 0.0 };
        let world = world_create(gravity);
        if world.is_null() {
            panic!("world_create");
        }
        let cloud = granular_create(world, gravity, 120.0, 1.0e9, 2.0e6, 0.6, 0.3);
        if cloud == u32::MAX {
            panic!("granular_create");
        }
        // ⟦一个颗粒承受潮汐拉伸；第 4 节的循环生成 2109 个。|One grain carries the tidal stretch; the section-4 loop spawns 2109.⟧
        if granular_add_particle(world, cloud, -2000.0, 0.0, 0.0,
                                 -0.1386, 0.0, 0.0, 7.945e9, 120.0) == u32::MAX {
            panic!("granular_add_particle");
        }
        println!("{} grains after the hand-off", granular_particle_count(world, cloud));
        world_destroy(world);
    }
}"##;

/// Tidal disruption at the Roche limit — the formula's two limits, the close
/// approach in cosmos, and the hand-off of the break-up to a granular comet in
/// core.
///
/// Prose lives in `i18n/locales/*.ftl` (`ro-*`); the code lives in the constants
/// above so a snippet can never be mangled by the i18n pipeline. The page crosses
/// the one dependency edge the workspace forbids, `mps-cosmos` -> `mps-core`, and
/// shows that it is crossed with numbers, not calls.
pub fn RocheTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-roche", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("ro-tag") } }
                h1 { class: "page-title", { t!("ro-title") } }
                p { class: "page-desc", { t!("ro-desc") } }
            }
            div { class: "page-index", "T·51" }
        }

        // ── Opening ─────────────────────────────────────────────────────
        div { class: "section-card",
            p { class: "p-lead", { t!("ro-intro") } }
        }

        // ── 1. The two limits ───────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ro-s1-title") } }
            p { class: "p-lead", { t!("ro-s1-p1") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(RO_S1_C) } } }
            }
            p { class: "p-muted", { t!("ro-s1-p2") } }
            p { class: "p-muted", { t!("ro-s1-p3") } }
        }

        // ── 2. The approach orbit ───────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ro-s2-title") } }
            p { class: "p-lead", { t!("ro-s2-p1") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(RO_S2_C) } } }
            }
            p { class: "p-muted", { t!("ro-s2-p2") } }
            p { class: "p-muted", { t!("ro-s2-p3") } }
        }

        // ── 3. The hand-off ─────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ro-s3-title") } }
            p { class: "p-lead", { t!("ro-s3-p1") } }

            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("ro-s3-th1") } }
                        th { { t!("ro-s3-th2") } }
                        th { { t!("ro-s3-th3") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("ro-s3-r1c1") } }
                            td { { t!("ro-s3-r1c2") } }
                            td { { t!("ro-s3-r1c3") } }
                        }
                        tr {
                            td { { t!("ro-s3-r2c1") } }
                            td { { t!("ro-s3-r2c2") } }
                            td { { t!("ro-s3-r2c3") } }
                        }
                        tr {
                            td { { t!("ro-s3-r3c1") } }
                            td { { t!("ro-s3-r3c2") } }
                            td { { t!("ro-s3-r3c3") } }
                        }
                        tr {
                            td { { t!("ro-s3-r4c1") } }
                            td { { t!("ro-s3-r4c2") } }
                            td { { t!("ro-s3-r4c3") } }
                        }
                        tr {
                            td { { t!("ro-s3-r5c1") } }
                            td { { t!("ro-s3-r5c2") } }
                            td { { t!("ro-s3-r5c3") } }
                        }
                        tr {
                            td { { t!("ro-s3-r6c1") } }
                            td { { t!("ro-s3-r6c2") } }
                            td { { t!("ro-s3-r6c3") } }
                        }
                        tr {
                            td { { t!("ro-s3-r7c1") } }
                            td { { t!("ro-s3-r7c2") } }
                            td { { t!("ro-s3-r7c3") } }
                        }
                        tr {
                            td { { t!("ro-s3-r8c1") } }
                            td { { t!("ro-s3-r8c2") } }
                            td { { t!("ro-s3-r8c3") } }
                        }
                    }
                }
            }

            p { class: "p-muted", { t!("ro-s3-p2") } }
            p { class: "p-muted", { t!("ro-s3-p3") } }
            div { class: "callout-note",
                p { { t!("ro-s3-note") } }
            }
        }

        // ── 4. The comet made of grains ─────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ro-s4-title") } }
            p { class: "p-lead", { t!("ro-s4-p1") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(RO_S4_C) } } }
            }
            p { class: "p-muted", { t!("ro-s4-p2") } }
            p { class: "p-muted", { t!("ro-s4-p3") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(RO_S4_COUNT_C) } } }
            }
            p { class: "p-muted", { t!("ro-s4-p4") } }
        }

        // ── 5. Three languages ──────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ro-s5-title") } }
            p { class: "p-lead", { t!("ro-s5-p1") } }

            div { class: "code-lang-group",
                pre { "data-lang": "c", code { { crate::code_loc::loc(RO_MAIN_C) } } }
                pre { "data-lang": "jni", code { { crate::code_loc::loc(RO_MAIN_JNI) } } }
                pre { "data-lang": "ffm", code { { crate::code_loc::loc(RO_MAIN_FFM) } } }
                pre { "data-lang": "rust", code { { crate::code_loc::loc(RO_MAIN_RUST) } } }
            }

            div { class: "callout-note",
                p { { t!("ro-s5-note") } }
            }

            p { class: "p-muted", { t!("ro-s5-p2") } }
        }

        }
    }
}
