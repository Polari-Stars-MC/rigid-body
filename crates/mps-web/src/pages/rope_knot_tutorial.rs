use dioxus::prelude::*;
use dioxus_i18n::t;

// The code stays in module-level constants: a literal inside `rsx!` is parsed as
// a format string, so the braces of a C block or a Java class body would start an
// interpolation. Interpolating the constant as an expression renders verbatim.
//
// Every C name below is an entry of the generated header
// (`crates/mps-core/include/rigid_body.h`, grepped for `rope_knot_`); every Java
// name is a `jni!` declaration in
// `crates/mps-jni/src/rapier/{lifecycle,state}/rope_knot.rs`. The counts are the
// ones `crates/mps-core/src/rapier/rope_knot.rs` implements, not values from a
// design note.

const RK_S1_CREATE: &str = r##"// ⟦pattern 是标签，不是数量：0 单结，1 八字结，2 方辫，|pattern is a tag, not a count: 0 overhand, 1 figure-eight, 2 square braid,⟧
// ⟦3 圆辫，4 自定义。没有称人结标签；称人结是通过 control_points|3 round braid, 4 custom. There is no bowline tag; a bowline is a custom⟧
// ⟦传入的自定义折线。|polyline handed in through control_points.⟧
enum { PATTERN_OVERHAND = 0, PATTERN_FIGURE_EIGHT = 1,
       PATTERN_SQUARE_BRAID = 2, PATTERN_ROUND_BRAID = 3,
       PATTERN_CUSTOM = 4 };

// ⟦一个共面 17 点的称人结：站立段、小环、|A bowline as 17 points in one plane: the standing part, the small loop, the⟧
// ⟦穿回该环的绳尾，以及它留下的绳眼。|tail back through that loop, and the eye it leaves behind.⟧
static const struct Vec3 BOWLINE[17] = {
    {0.00, 1.50, 0.00},   // ⟦你握住的一端|the end you hold⟧
    {0.18, 1.50, 0.02},
    {0.30, 1.50, 0.12},   // ⟦进入小环|into the small loop⟧
    {0.34, 1.50, 0.24},
    {0.28, 1.50, 0.34},
    {0.16, 1.50, 0.36},
    {0.08, 1.50, 0.27},
    {0.10, 1.50, 0.16},   // ⟦绳尾穿回环中|the tail crosses back through the loop⟧
    {0.22, 1.50, 0.12},
    {0.38, 1.50, 0.18},   // ⟦进入绳眼|into the eye⟧
    {0.52, 1.50, 0.30},
    {0.58, 1.50, 0.48},
    {0.50, 1.50, 0.66},
    {0.34, 1.50, 0.74},
    {0.20, 1.50, 0.66},
    {0.16, 1.50, 0.50},   // ⟦绳尾沿站立段旁边延伸|the tail runs beside the standing part⟧
    {0.24, 1.50, 0.40},
};

static uint32_t make_knot(struct WorldHandle *world, uint32_t pattern,
                          uint32_t strands, const struct Vec3 *points,
                          uint32_t point_count) {
    // ⟦radius       > 0 且有限：碰撞代理球的半径。|radius      > 0 and finite: the collision-proxy ball radius.⟧
    // ⟦stiffness  >= 0 且有限：build 会将其转换为柔度 1/stiffness。|stiffness  >= 0 and finite: build turns it into compliance 1/stiffness.⟧
    // ⟦friction   >= 0 且有限：写入每个代理碰撞体。|friction   >= 0 and finite: written onto every proxy collider.⟧
    // ⟦density     > 0 且有限：构建时的粒子质量。|density     > 0 and finite: the particle mass at build time.⟧
    uint32_t id = rope_knot_create(world, pattern, strands, points, point_count,
                                   0.05, 100.0, 0.4, 1000.0);
    if (id == UINT32_MAX)
        printf("rope_knot_create(%u): %u\n", pattern, last_error_code());
    return id;
}

uint32_t overhand = make_knot(world, PATTERN_OVERHAND, 1, NULL, 0);
uint32_t bowline  = make_knot(world, PATTERN_CUSTOM, 1, BOWLINE,
                              (uint32_t)(sizeof BOWLINE / sizeof BOWLINE[0]));"##;

const RK_S2_BUILD: &str = r##"// ⟦start -> end 是程序化图案铺设所沿的跨距：|start -> end is the span the procedural patterns are laid along:⟧
//   ⟦overhand     24 个粒子，一个振幅为 `radius` 的正弦回环|overhand     24 particles, one sine turn of amplitude `radius`⟧
//   ⟦figure-eight 32 个粒子，两个回环|figure-eight 32 particles, two turns⟧
//   ⟦braids       每股 20 个粒子，位于 4 圈螺旋上，按股分配相位|braids       20 particles per strand on a 4-turn helix, phase-split by strand⟧
//   ⟦custom       原样使用控制点；跨距不属于形状的一部分|custom       the control points verbatim; the span is not part of the shape⟧
struct Vec3 start = {0.0, 1.5, 0.0};
struct Vec3 end   = {0.0, 1.5, 2.0};

if (!rope_knot_build(world, overhand, start, end)._0)
    printf("overhand build: %u\n", last_error_code());
if (!rope_knot_build(world, bowline, start, end)._0)
    printf("bowline build: %u\n", last_error_code());

// ⟦先验证跨距，再查询图案：长度小于 1e-9 会返回|The span is validated before the pattern is consulted: a length under 1e-9 is⟧
// ⟦ERR_INVALID_ARGUMENT，即使自定义结从不将其用作几何体。|ERR_INVALID_ARGUMENT even for a custom knot, which never uses it as geometry.⟧
// ⟦第二次 build 返回 ERR_UNSUPPORTED；未知 id 返回 ERR_NOT_FOUND。|A second build is ERR_UNSUPPORTED; an unknown id is ERR_NOT_FOUND.⟧"##;

const RK_S3_STRANDS: &str = r##"// ⟦每股一个软体。结或自定义图案恰好拥有一个，位于|One soft body per strand. A knot or a custom pattern owns exactly one, at⟧
// ⟦索引 0；辫子拥有 strand_count 个，索引 i 就是第 i 股。|index 0; a braid owns strand_count of them, and index i is the i-th strand.⟧
uint32_t body = rope_knot_strand_soft_body(world, overhand, 0);
if (body == UINT32_MAX)
    printf("strand 0: %u\n", last_error_code());

// ⟦该 id 是稠密软体 id，因此整个 soft_body_* 系列都适用于|The id is the dense soft-body id, so the whole soft_body_* family applies to⟧
// ⟦单股。两个读取函数都是两阶段：空输出仍返回总数。|one strand. Both readers are two-stage: a null output still returns the total.⟧
uint32_t n = soft_body_read_particles(world, body, NULL, NULL, 0);
struct Vec3 *pos = malloc(n * sizeof(*pos));
if (soft_body_read_particles(world, body, pos, NULL, n) != n)
    printf("particles: %u\n", last_error_code());

uint32_t edges = soft_body_read_stress(world, body, NULL, 0);
double *strain = malloc(edges * sizeof(*strain));
if (soft_body_read_stress(world, body, strain, edges) != edges)
    printf("stress: %u\n", last_error_code());

// ⟦strain[e] = (当前长度 - 静止长度) / 静止长度，边被拉伸时|strain[e] = (current length - rest length) / rest length, positive when the⟧
// ⟦为正；结对每对相邻粒子生成一条边。|edge is stretched; knots get one edge per pair of neighbouring particles.⟧"##;

const RK_S4_LOAD: &str = r##"// ⟦结没有固定参数：每个粒子初始都是自由的。用一个固定刚体|A knot has no pin argument: every particle starts free. Hold one end with a⟧
// ⟦放在该粒子的位置，然后将粒子附加到它上面；|fixed body at that particle's position, then attach the particle to it; the⟧
// ⟦被附加的粒子在每一步都由刚体位姿驱动。|attached particle is driven from the body pose on every step.⟧
struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(1);   // ⟦1 = 固定|1 = fixed⟧
rigid_body_builder_set_translation(builder, (struct Vec3){ pos[0].x, pos[0].y, pos[0].z });
RigidBodyHandleRaw anchor = world_insert_rigid_body(world, rigid_body_builder_build(builder));
if (!soft_body_attach_particle(world, body, 0, anchor, pos[0])._0)
    printf("attach: %u\n", last_error_code());

// ⟦载荷是风场：作用于每个自由粒子的恒定加速度|The load is the wind field: a constant acceleration on every free particle⟧
// ⟦（F = m*a - m*drag*v，此处 drag 为 0），存储在系统上并推送到|(F = m*a - m*drag*v with drag 0 here), stored on the system and pushed into⟧
// ⟦每股。build 会重新应用已存储的风，因此提前设置也可以。|each strand. build re-applies a stored wind, so setting it earlier is fine.⟧
if (!rope_knot_set_wind(world, overhand, (struct Vec3){0.0, 0.0, -2.0})._0)
    printf("wind: %u\n", last_error_code());

for (int f = 0; f < 240; f++)
    world_step(world, 1.0 / 60.0);           // ⟦dt 在 (0, 1] 内|dt in (0, 1]⟧

// ⟦滑移读数，来自相同回读的三个数字：|The slip read-out, three numbers from the same read-backs:⟧
//   ⟦reach       绳尾粒子到被固定粒子的直线距离|reach       tail particle to held particle, straight line⟧
//   ⟦bulge       离该直线最远的粒子：回环还在吗？|bulge       furthest particle from that line: are the turns still there?⟧
//   ⟦peak strain 最大边应变：有多少运动是绳索本身的|peak strain largest edge strain: how much of the motion is the rope itself⟧
soft_body_read_particles(world, body, pos, NULL, n);"##;

const RK_MAIN_C: &str = r##"// ⟦单结：构建它，固定一端，施加载荷风，测量滑移。|Overhand knot: build it, hold one end, load it with wind, measure the slip.⟧
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "rigid_body.h"

int main(void) {
    struct WorldHandle *world = world_create((struct Vec3){0.0, -9.81, 0.0});
    if (!world) { printf("world: %u\n", last_error_code()); return 1; }

    // ⟦1. 系统：pattern 0 = 单结，1 股，5 cm 绳索。|1. The system: pattern 0 = overhand, 1 strand, 5 cm rope.⟧
    uint32_t knot = rope_knot_create(world, 0, 1, NULL, 0, 0.05, 100.0, 0.4, 1000.0);
    if (knot == UINT32_MAX) { printf("create: %u\n", last_error_code()); return 1; }

    // ⟦2. 几何：沿 +z 的 2 m 跨距 -> 24 个粒子，23 个距离约束。|2. Geometry: 2 m span along +z -> 24 particles, 23 distance constraints.⟧
    if (!rope_knot_build(world, knot, (struct Vec3){0.0, 1.5, 0.0},
                         (struct Vec3){0.0, 1.5, 2.0})._0) {
        printf("build: %u\n", last_error_code());
        return 1;
    }

    // ⟦3. 股的索引 0 是结唯一拥有的一股。|3. Strand index 0 is the only strand a knot owns.⟧
    uint32_t body = rope_knot_strand_soft_body(world, knot, 0);
    if (body == UINT32_MAX) { printf("strand: %u\n", last_error_code()); return 1; }

    uint32_t n = soft_body_read_particles(world, body, NULL, NULL, 0);
    struct Vec3 *pos = malloc(n * sizeof(*pos));
    if (!pos || soft_body_read_particles(world, body, pos, NULL, n) != n) {
        printf("particles: %u\n", last_error_code());
        return 1;
    }

    // ⟦4. 用固定刚体固定粒子 0。|4. Hold particle 0 with a fixed body.⟧
    struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(1);
    rigid_body_builder_set_translation(builder, (struct Vec3){ pos[0].x, pos[0].y, pos[0].z });
    RigidBodyHandleRaw anchor =
        world_insert_rigid_body(world, rigid_body_builder_build(builder));
    if (!anchor || !soft_body_attach_particle(world, body, 0, anchor, pos[0])._0) {
        printf("anchor: %u\n", last_error_code());
        return 1;
    }

    // ⟦5. 载荷：风沿 -z 方向，远离被固定的一端。|5. Load: wind along -z, away from the held end.⟧
    if (!rope_knot_set_wind(world, knot, (struct Vec3){0.0, 0.0, -2.0})._0) {
        printf("wind: %u\n", last_error_code());
        return 1;
    }

    // ⟦6. 步进，然后回读几何和应变。|6. Step, then read the geometry and the strain back.⟧
    for (int f = 0; f < 240; f++)
        world_step(world, 1.0 / 60.0);
    soft_body_read_particles(world, body, pos, NULL, n);

    uint32_t edges = soft_body_read_stress(world, body, NULL, 0);
    double *strain = malloc(edges * sizeof(*strain));
    soft_body_read_stress(world, body, strain, edges);

    double dx = pos[n - 1].x - pos[0].x;
    double dy = pos[n - 1].y - pos[0].y;
    double dz = pos[n - 1].z - pos[0].z;
    double reach = sqrt(dx * dx + dy * dy + dz * dz);
    double norm = reach * reach > 1e-12 ? reach * reach : 1.0;

    double bulge = 0.0;
    for (uint32_t i = 0; i < n; i++) {
        double ax = pos[i].x - pos[0].x, ay = pos[i].y - pos[0].y, az = pos[i].z - pos[0].z;
        double t = (ax * dx + ay * dy + az * dz) / norm;
        double px = ax - t * dx, py = ay - t * dy, pz = az - t * dz;
        double d = sqrt(px * px + py * py + pz * pz);
        if (d > bulge) bulge = d;
    }
    double peak = 0.0;
    for (uint32_t e = 0; e < edges; e++)
        if (strain[e] > peak) peak = strain[e];

    printf("reach %.4f m, bulge %.4f m, peak strain %.6f\n", reach, bulge, peak);

    free(strain);
    free(pos);
    rope_knot_remove(world, knot);          // ⟦先代理，再软体|proxies first, then the soft bodies⟧
    world_destroy(world);
    return 0;
}"##;

const RK_MAIN_JNI: &str = r##"// ⟦KnotJni.java——通过 org.polaris2023.mps.MPSNative 运行同样的流程。|KnotJni.java — the same run through org.polaris2023.mps.MPSNative.⟧
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class KnotJni {
    public static void main(String[] args) {
        System.load(args[0]);                                  // ⟦libmps.so / mps.dll|libmps.so / mps.dll⟧
        long world = worldCreate(0, -9.81, 0);

        // ⟦ropeKnotCreate 通过句柄失败映射器返回 id：|ropeKnotCreate returns the id through the handle failure mapper: a⟧
        // ⟦创建失败时为 4294967295（u32::MAX），id 为 0 的系统是 -1，因此|failed create is 4294967295 (u32::MAX) and the id-0 system is -1, so⟧
        // ⟦abiLastErrorCode() 才是失败判断，而不是符号。|abiLastErrorCode() is the failure test, not the sign.⟧
        long created = ropeKnotCreate(world, 0, 1, 0L, 0, 0.05, 100.0, 0.4, 1000.0);
        if (abiLastErrorCode() != 0)
            throw new IllegalStateException("create: " + abiLastErrorCode());
        int knot = (int) created;

        if (!ropeKnotBuild(world, knot, 0, 1.5, 0, 0, 1.5, 2))
            throw new IllegalStateException("build: " + abiLastErrorCode());

        int body = ropeKnotStrandSoftBody(world, knot, 0);
        if (body < 0) throw new IllegalStateException("strand: " + abiLastErrorCode());

        try (Arena arena = Arena.ofConfined()) {
            int n = softBodyReadParticles(world, body, 0L, 0L, 0);   // ⟦探测总数|probe the total⟧
            MemorySegment pos = arena.allocate(24L * n, 8);          // ⟦Vec3 = 3 x f64|Vec3 = 3 x f64⟧
            if (softBodyReadParticles(world, body, pos.address(), 0L, n) != n)
                throw new IllegalStateException("particles: " + abiLastErrorCode());

            long builder = rigidBodyBuilderCreate(1);                // ⟦1 = 固定|1 = fixed⟧
            rigidBodyBuilderSetTranslation(builder,
                    pos.get(ValueLayout.JAVA_DOUBLE, 0),
                    pos.get(ValueLayout.JAVA_DOUBLE, 8),
                    pos.get(ValueLayout.JAVA_DOUBLE, 16));
            long anchor = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
            if (anchor < 0) throw new IllegalStateException("anchor: " + abiLastErrorCode());
            if (!softBodyAttachParticle(world, body, 0, anchor,
                    pos.get(ValueLayout.JAVA_DOUBLE, 0),
                    pos.get(ValueLayout.JAVA_DOUBLE, 8),
                    pos.get(ValueLayout.JAVA_DOUBLE, 16)))
                throw new IllegalStateException("attach: " + abiLastErrorCode());

            if (!ropeKnotSetWind(world, knot, 0, 0, -2))
                throw new IllegalStateException("wind: " + abiLastErrorCode());

            for (int f = 0; f < 240; f++) worldStep(world, 1.0 / 60.0);
            softBodyReadParticles(world, body, pos.address(), 0L, n);

            int edges = softBodyReadStress(world, body, 0L, 0);
            MemorySegment strain = arena.allocate(8L * edges, 8);
            if (softBodyReadStress(world, body, strain.address(), edges) != edges)
                throw new IllegalStateException("stress: " + abiLastErrorCode());

            double x0 = pos.get(ValueLayout.JAVA_DOUBLE, 0);
            double y0 = pos.get(ValueLayout.JAVA_DOUBLE, 8);
            double z0 = pos.get(ValueLayout.JAVA_DOUBLE, 16);
            double x1 = pos.get(ValueLayout.JAVA_DOUBLE, 24L * (n - 1));
            double y1 = pos.get(ValueLayout.JAVA_DOUBLE, 24L * (n - 1) + 8);
            double z1 = pos.get(ValueLayout.JAVA_DOUBLE, 24L * (n - 1) + 16);

            double dx = x1 - x0, dy = y1 - y0, dz = z1 - z0;
            double reach = Math.sqrt(dx * dx + dy * dy + dz * dz);
            double norm = Math.max(reach * reach, 1e-12);
            double bulge = 0.0;
            for (int i = 0; i < n; i++) {
                double ax = pos.get(ValueLayout.JAVA_DOUBLE, 24L * i) - x0;
                double ay = pos.get(ValueLayout.JAVA_DOUBLE, 24L * i + 8) - y0;
                double az = pos.get(ValueLayout.JAVA_DOUBLE, 24L * i + 16) - z0;
                double t = (ax * dx + ay * dy + az * dz) / norm;
                double px = ax - t * dx, py = ay - t * dy, pz = az - t * dz;
                bulge = Math.max(bulge, Math.sqrt(px * px + py * py + pz * pz));
            }
            double peak = 0.0;
            for (int e = 0; e < edges; e++)
                peak = Math.max(peak, strain.get(ValueLayout.JAVA_DOUBLE, 8L * e));

            System.out.printf("reach %.4f m, bulge %.4f m, peak strain %.6f%n",
                    reach, bulge, peak);
        }

        ropeKnotRemove(world, knot);
        worldDestroy(world);
    }
}"##;

const RK_MAIN_FFM: &str = r##"// ⟦KnotFfm.java——使用 Linker/SymbolLookup 运行同样的流程；没有包装层。|KnotFfm.java — the same run with Linker/SymbolLookup; no wrapper layer.⟧
import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.MemoryLayout;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.SymbolLookup;
import java.lang.foreign.ValueLayout;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

public final class KnotFfm {
    private static final Linker LINKER = Linker.nativeLinker();
    private static final MemoryLayout VEC3 = MemoryLayout.structLayout(
            ValueLayout.JAVA_DOUBLE, ValueLayout.JAVA_DOUBLE, ValueLayout.JAVA_DOUBLE);
    private static final MemoryLayout BOOL1 = MemoryLayout.structLayout(ValueLayout.JAVA_BYTE);

    private static MethodHandle down(SymbolLookup lib, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(
                lib.find(name).orElseThrow(
                        () -> new IllegalStateException("missing export: " + name)),
                fd);
    }

    private static MemorySegment vec3(Arena arena, double x, double y, double z) {
        MemorySegment v = arena.allocate(VEC3);
        v.set(ValueLayout.JAVA_DOUBLE, 0, x);
        v.set(ValueLayout.JAVA_DOUBLE, 8, y);
        v.set(ValueLayout.JAVA_DOUBLE, 16, z);
        return v;
    }

    public static void main(String[] args) throws Throwable {
        try (Arena arena = Arena.ofConfined()) {
            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(args[0]), arena);

            // ⟦先探测：它表明这个 cdylib 是普通的 extern "C" 接口。|The probe first: it says this cdylib is a plain extern "C" surface.⟧
            MethodHandle supportsFfm = down(lib, "abi_supports_ffm",
                    FunctionDescriptor.of(BOOL1));
            if (((MemorySegment) supportsFfm.invokeExact()).get(ValueLayout.JAVA_BYTE, 0) == 0)
                throw new IllegalStateException("abi_supports_ffm() is false");

            MethodHandle worldCreate = down(lib, "world_create",
                    FunctionDescriptor.of(ValueLayout.ADDRESS, VEC3));
            MethodHandle worldStep = down(lib, "world_step",
                    FunctionDescriptor.ofVoid(ValueLayout.ADDRESS, ValueLayout.JAVA_DOUBLE));
            MethodHandle worldDestroy = down(lib, "world_destroy",
                    FunctionDescriptor.ofVoid(ValueLayout.ADDRESS));
            MethodHandle lastError = down(lib, "last_error_code",
                    FunctionDescriptor.of(ValueLayout.JAVA_INT));

            // ⟦Vec3 按值传递，因此描述符携带一个 24 字节的结构体|Vec3 is passed by value, so the descriptor carries a 24-byte struct⟧
            // ⟦布局；control_points 仍是指针（ADDRESS）。|layout; control_points stays a pointer (ADDRESS).⟧
            MethodHandle create = down(lib, "rope_knot_create", FunctionDescriptor.of(
                    ValueLayout.JAVA_INT, ValueLayout.ADDRESS, ValueLayout.JAVA_INT,
                    ValueLayout.JAVA_INT, ValueLayout.ADDRESS, ValueLayout.JAVA_INT,
                    ValueLayout.JAVA_DOUBLE, ValueLayout.JAVA_DOUBLE,
                    ValueLayout.JAVA_DOUBLE, ValueLayout.JAVA_DOUBLE));
            MethodHandle build = down(lib, "rope_knot_build", FunctionDescriptor.of(
                    BOOL1, ValueLayout.ADDRESS, ValueLayout.JAVA_INT, VEC3, VEC3));
            MethodHandle strand = down(lib, "rope_knot_strand_soft_body", FunctionDescriptor.of(
                    ValueLayout.JAVA_INT, ValueLayout.ADDRESS, ValueLayout.JAVA_INT,
                    ValueLayout.JAVA_INT));
            MethodHandle setWind = down(lib, "rope_knot_set_wind", FunctionDescriptor.of(
                    BOOL1, ValueLayout.ADDRESS, ValueLayout.JAVA_INT, VEC3));
            MethodHandle readParticles = down(lib, "soft_body_read_particles",
                    FunctionDescriptor.of(ValueLayout.JAVA_INT, ValueLayout.ADDRESS,
                            ValueLayout.JAVA_INT, ValueLayout.ADDRESS,
                            ValueLayout.ADDRESS, ValueLayout.JAVA_INT));
            MethodHandle readStress = down(lib, "soft_body_read_stress",
                    FunctionDescriptor.of(ValueLayout.JAVA_INT, ValueLayout.ADDRESS,
                            ValueLayout.JAVA_INT, ValueLayout.ADDRESS,
                            ValueLayout.JAVA_INT));
            MethodHandle attach = down(lib, "soft_body_attach_particle",
                    FunctionDescriptor.of(BOOL1, ValueLayout.ADDRESS, ValueLayout.JAVA_INT,
                            ValueLayout.JAVA_INT, ValueLayout.JAVA_LONG, VEC3));
            MethodHandle bodyBuilder = down(lib, "rigid_body_builder_create",
                    FunctionDescriptor.of(ValueLayout.ADDRESS, ValueLayout.JAVA_INT));
            MethodHandle builderAt = down(lib, "rigid_body_builder_set_translation",
                    FunctionDescriptor.ofVoid(ValueLayout.ADDRESS, ValueLayout.JAVA_DOUBLE,
                            ValueLayout.JAVA_DOUBLE, ValueLayout.JAVA_DOUBLE));
            MethodHandle builderBuild = down(lib, "rigid_body_builder_build",
                    FunctionDescriptor.of(ValueLayout.ADDRESS, ValueLayout.ADDRESS));
            MethodHandle insertBody = down(lib, "world_insert_rigid_body",
                    FunctionDescriptor.of(ValueLayout.JAVA_LONG, ValueLayout.ADDRESS,
                            ValueLayout.ADDRESS));

            MemorySegment world =
                    (MemorySegment) worldCreate.invokeExact(vec3(arena, 0, -9.81, 0));

            // ⟦id 是原始 u32：0 是有效结，失败时 -1 对应 u32::MAX。|The id is the raw u32: 0 is a valid knot, -1 is u32::MAX on failure.⟧
            int knot = (int) create.invokeExact(world, 0, 1, MemorySegment.NULL, 0,
                    0.05, 100.0, 0.4, 1000.0);
            if (knot == -1)
                throw new IllegalStateException("create: " + (int) lastError.invokeExact());

            MemorySegment built = (MemorySegment) build.invokeExact(world, knot,
                    vec3(arena, 0, 1.5, 0), vec3(arena, 0, 1.5, 2));
            if (built.get(ValueLayout.JAVA_BYTE, 0) == 0)
                throw new IllegalStateException("build: " + (int) lastError.invokeExact());

            int body = (int) strand.invokeExact(world, knot, 0);
            if (body == -1)
                throw new IllegalStateException("strand: " + (int) lastError.invokeExact());

            int n = (int) readParticles.invokeExact(world, body, MemorySegment.NULL,
                    MemorySegment.NULL, 0);
            MemorySegment pos = arena.allocate(24L * n, 8);
            readParticles.invokeExact(world, body, pos, MemorySegment.NULL, n);

            MemorySegment builder = (MemorySegment) bodyBuilder.invokeExact(1);
            builderAt.invokeExact(builder, pos.get(ValueLayout.JAVA_DOUBLE, 0),
                    pos.get(ValueLayout.JAVA_DOUBLE, 8), pos.get(ValueLayout.JAVA_DOUBLE, 16));
            long anchor = (long) insertBody.invokeExact(world,
                    (MemorySegment) builderBuild.invokeExact(builder));
            MemorySegment p0 = vec3(arena, pos.get(ValueLayout.JAVA_DOUBLE, 0),
                    pos.get(ValueLayout.JAVA_DOUBLE, 8), pos.get(ValueLayout.JAVA_DOUBLE, 16));
            if (((MemorySegment) attach.invokeExact(world, body, 0, anchor, p0))
                    .get(ValueLayout.JAVA_BYTE, 0) == 0)
                throw new IllegalStateException("attach: " + (int) lastError.invokeExact());

            if (((MemorySegment) setWind.invokeExact(world, knot, vec3(arena, 0, 0, -2)))
                    .get(ValueLayout.JAVA_BYTE, 0) == 0)
                throw new IllegalStateException("wind: " + (int) lastError.invokeExact());

            for (int f = 0; f < 240; f++) worldStep.invokeExact(world, 1.0 / 60.0);

            readParticles.invokeExact(world, body, pos, MemorySegment.NULL, n);
            int edges = (int) readStress.invokeExact(world, body, MemorySegment.NULL, 0);
            MemorySegment strain = arena.allocate(8L * edges, 8);
            readStress.invokeExact(world, body, strain, edges);

            double x0 = pos.get(ValueLayout.JAVA_DOUBLE, 0);
            double y0 = pos.get(ValueLayout.JAVA_DOUBLE, 8);
            double z0 = pos.get(ValueLayout.JAVA_DOUBLE, 16);
            double dx = pos.get(ValueLayout.JAVA_DOUBLE, 24L * (n - 1)) - x0;
            double dy = pos.get(ValueLayout.JAVA_DOUBLE, 24L * (n - 1) + 8) - y0;
            double dz = pos.get(ValueLayout.JAVA_DOUBLE, 24L * (n - 1) + 16) - z0;
            double reach = Math.sqrt(dx * dx + dy * dy + dz * dz);
            double norm = Math.max(reach * reach, 1e-12);
            double bulge = 0.0;
            for (int i = 0; i < n; i++) {
                double ax = pos.get(ValueLayout.JAVA_DOUBLE, 24L * i) - x0;
                double ay = pos.get(ValueLayout.JAVA_DOUBLE, 24L * i + 8) - y0;
                double az = pos.get(ValueLayout.JAVA_DOUBLE, 24L * i + 16) - z0;
                double t = (ax * dx + ay * dy + az * dz) / norm;
                double px = ax - t * dx, py = ay - t * dy, pz = az - t * dz;
                bulge = Math.max(bulge, Math.sqrt(px * px + py * py + pz * pz));
            }
            double peak = 0.0;
            for (int e = 0; e < edges; e++)
                peak = Math.max(peak, strain.get(ValueLayout.JAVA_DOUBLE, 8L * e));

            System.out.printf("reach %.4f m, bulge %.4f m, peak strain %.6f%n",
                    reach, bulge, peak);
            worldDestroy.invokeExact(world);
        }
    }
}"##;

const RK_MAIN_RUST: &str = r##"// ⟦rope_knot.rs——构建单结，固定一端，施加载荷风，并|rope_knot.rs - build an overhand knot, hold one end, load it with wind, and⟧
// ⟦测量滑移。  构建：rustc rope_knot.rs -L target/release|measure the slip.  Build: rustc rope_knot.rs -L target/release⟧
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Vec3 { x: f64, y: f64, z: f64 }

// ⟦struct Bool 是一个字节：非零字段为真。|struct Bool is one byte: a non-zero field is true.⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct Bool { _0: u8 }

#[repr(C)]
struct WorldHandle { _private: [u8; 0] }
#[repr(C)]
struct RigidBodyBuilderHandle { _private: [u8; 0] }
#[repr(C)]
struct RigidBodyMemHandle { _private: [u8; 0] }

#[link(name = "mps")]
unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn world_step(world: *mut WorldHandle, delta_seconds: f64);
    fn rigid_body_builder_create(status: u32) -> *mut RigidBodyBuilderHandle;
    fn rigid_body_builder_build(builder: *mut RigidBodyBuilderHandle) -> *mut RigidBodyMemHandle;
    fn rigid_body_builder_set_translation(builder: *mut RigidBodyBuilderHandle,
                                          translation: Vec3);
    fn world_insert_rigid_body(world: *mut WorldHandle,
                               memory_handle: *mut RigidBodyMemHandle) -> u64;
    fn rope_knot_create(world: *mut WorldHandle, pattern: u32, strand_count: u32,
                        control_points: *const Vec3, control_point_count: u32,
                        radius: f64, stiffness: f64, self_friction: f64,
                        density: f64) -> u32;
    fn rope_knot_build(world: *mut WorldHandle, id: u32, start: Vec3, end: Vec3) -> Bool;
    fn rope_knot_strand_soft_body(world: *mut WorldHandle, id: u32,
                                  strand_index: u32) -> u32;
    fn rope_knot_set_wind(world: *mut WorldHandle, id: u32, wind: Vec3) -> Bool;
    fn rope_knot_remove(world: *mut WorldHandle, id: u32) -> Bool;
    fn soft_body_attach_particle(world: *mut WorldHandle, id: u32, particle: u32,
                                 body: u64, attach_point: Vec3) -> Bool;
    fn soft_body_read_particles(world: *const WorldHandle, id: u32, out_pos: *mut Vec3,
                                out_inv_mass: *mut f64, capacity: u32) -> u32;
    fn soft_body_read_stress(world: *const WorldHandle, id: u32, out_strain: *mut f64,
                             capacity: u32) -> u32;
    fn last_error_code() -> u32;
}

fn v3(x: f64, y: f64, z: f64) -> Vec3 { Vec3 { x, y, z } }

fn main() {
    // ⟦SAFETY：世界 cdylib 在整个进程生命周期内已加载，并且|SAFETY: the world cdylib is loaded for the process lifetime, and every⟧
    // ⟦下面的每个句柄都来自此函数中对该世界的创建调用。|handle below comes from a create call on this world in this function.⟧
    unsafe {
        let world = world_create(v3(0.0, -9.81, 0.0));
        if world.is_null() { println!("world: {}", last_error_code()); return; }

        // ⟦1. 系统：pattern 0 = 单结，1 股，5 cm 绳索。|1. The system: pattern 0 = overhand, 1 strand, 5 cm rope.⟧
        let knot = rope_knot_create(world, 0, 1, std::ptr::null(), 0,
                                    0.05, 100.0, 0.4, 1000.0);
        if knot == u32::MAX { world_destroy(world); return; }

        // ⟦2. 几何：沿 +z 的 2 m 跨距 -> 24 个粒子，23 个距离约束。|2. Geometry: 2 m span along +z -> 24 particles, 23 distance constraints.⟧
        if rope_knot_build(world, knot, v3(0.0, 1.5, 0.0), v3(0.0, 1.5, 2.0))._0 == 0 {
            println!("build: {}", last_error_code());
            world_destroy(world);
            return;
        }

        // ⟦3. 股的索引 0 是结唯一拥有的一股。|3. Strand index 0 is the only strand a knot owns.⟧
        let body = rope_knot_strand_soft_body(world, knot, 0);
        if body == u32::MAX { world_destroy(world); return; }

        // ⟦两个读取函数都是两阶段：空输出仍返回总数。|Both readers are two-stage: a null output still returns the total.⟧
        let n = soft_body_read_particles(world, body, std::ptr::null_mut(),
                                         std::ptr::null_mut(), 0);
        let mut pos = vec![Vec3::default(); n as usize];
        if soft_body_read_particles(world, body, pos.as_mut_ptr(),
                                    std::ptr::null_mut(), n) != n {
            println!("particles: {}", last_error_code());
            world_destroy(world);
            return;
        }

        // ⟦4. 用固定刚体固定粒子 0。|4. Hold particle 0 with a fixed body.⟧
        let builder = rigid_body_builder_create(1);         // ⟦1 = 固定|1 = fixed⟧
        rigid_body_builder_set_translation(builder, pos[0]);
        let anchor = world_insert_rigid_body(world, rigid_body_builder_build(builder));
        if anchor == 0 || soft_body_attach_particle(world, body, 0, anchor, pos[0])._0 == 0 {
            println!("anchor: {}", last_error_code());
            world_destroy(world);
            return;
        }

        // ⟦5. 载荷：风沿 -z 方向，远离被固定的一端。|5. Load: wind along -z, away from the held end.⟧
        if rope_knot_set_wind(world, knot, v3(0.0, 0.0, -2.0))._0 == 0 {
            println!("wind: {}", last_error_code());
            world_destroy(world);
            return;
        }

        // ⟦6. 步进，然后回读几何和应变。|6. Step, then read the geometry and the strain back.⟧
        for _ in 0..240 { world_step(world, 1.0 / 60.0); }
        soft_body_read_particles(world, body, pos.as_mut_ptr(), std::ptr::null_mut(), n);

        let edges = soft_body_read_stress(world, body, std::ptr::null_mut(), 0);
        let mut strain = vec![0.0f64; edges as usize];
        soft_body_read_stress(world, body, strain.as_mut_ptr(), edges);

        let dx = pos[n as usize - 1].x - pos[0].x;
        let dy = pos[n as usize - 1].y - pos[0].y;
        let dz = pos[n as usize - 1].z - pos[0].z;
        let reach = (dx * dx + dy * dy + dz * dz).sqrt();
        let norm = if reach * reach > 1e-12 { reach * reach } else { 1.0 };

        let mut bulge = 0.0f64;
        for i in 0..n as usize {
            let ax = pos[i].x - pos[0].x;
            let ay = pos[i].y - pos[0].y;
            let az = pos[i].z - pos[0].z;
            let t = (ax * dx + ay * dy + az * dz) / norm;
            let (px, py, pz) = (ax - t * dx, ay - t * dy, az - t * dz);
            let d = (px * px + py * py + pz * pz).sqrt();
            if d > bulge { bulge = d; }
        }
        let mut peak = 0.0f64;
        for e in 0..edges as usize {
            if strain[e] > peak { peak = strain[e]; }
        }

        println!("reach {:.4} m, bulge {:.4} m, peak strain {:.6}", reach, bulge, peak);

        rope_knot_remove(world, knot);          // ⟦先代理，再软体|proxies first, then the soft bodies⟧
        world_destroy(world);
    }
}"##;

/// Rope knots — the topology input of `rope_knot_create`, the geometry
/// `rope_knot_build` generates, strand indexing through
/// `rope_knot_strand_soft_body`, and a load test that measures whether the
/// turns of the knot survive.
///
/// Prose lives in `i18n/locales/*.ftl` (`rk-*`); the code lives in the
/// constants above so the site's i18n pipeline can never mangle a brace.
pub fn RopeKnotTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-rope-knot", class: "doc-section",

            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("rk-tag") } }
                    h1 { class: "page-title", { t!("rk-title") } }
                    p { class: "page-desc", { t!("rk-desc") } }
                }
                div { class: "page-index", "T·46" }
            }

            // ── Opening ─────────────────────────────────────────────────
            div { class: "section-card",
                p { class: "p-lead", { t!("rk-intro") } }
            }

            // ── 1. Topology input ───────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rk-s1-title") } }
                p { class: "p-lead", { t!("rk-s1-p1") } }
                p { class: "p-muted", { t!("rk-s1-p2") } }
                p { class: "p-muted", { t!("rk-s1-p3") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(RK_S1_CREATE) } } }
                }
                p { class: "p-muted", { t!("rk-s1-p4") } }
            }

            // ── 2. What build generates ─────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rk-s2-title") } }
                p { class: "p-lead", { t!("rk-s2-p1") } }
                p { class: "p-muted", { t!("rk-s2-p2") } }
                p { class: "p-muted", { t!("rk-s2-p3") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(RK_S2_BUILD) } } }
                }
                p { class: "p-muted", { t!("rk-s2-p4") } }
            }

            // ── 3. Strand indexing ──────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rk-s3-title") } }
                p { class: "p-lead", { t!("rk-s3-p1") } }
                p { class: "p-muted", { t!("rk-s3-p2") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(RK_S3_STRANDS) } } }
                }
                p { class: "p-muted", { t!("rk-s3-p3") } }
            }

            // ── 4. Tighten, load, measure the slip ──────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rk-s4-title") } }
                p { class: "p-lead", { t!("rk-s4-p1") } }
                p { class: "p-muted", { t!("rk-s4-p2") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(RK_S4_LOAD) } } }
                }
                p { class: "p-muted", { t!("rk-s4-p3") } }
                p { class: "p-muted", { t!("rk-s4-p4") } }
            }

            // ── 5. Cost and teardown ────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rk-s5-title") } }
                p { class: "p-lead", { t!("rk-s5-p1") } }
                p { class: "p-muted", { t!("rk-s5-p2") } }
                p { class: "p-muted", { t!("rk-s5-p3") } }
            }

            // ── 6. The complete program, four surfaces ──────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rk-s6-title") } }
                p { class: "p-lead", { t!("rk-s6-p1") } }
                p { class: "p-muted", { t!("rk-s6-p2") } }
                p { class: "p-muted", { t!("rk-s6-p3") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(RK_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(RK_MAIN_JNI) } } }
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(RK_MAIN_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(RK_MAIN_RUST) } } }
                }
            }

        }
    }
}
