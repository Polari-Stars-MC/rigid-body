use dioxus::prelude::*;
use dioxus_i18n::t;

// The snippets stay in module-level constants: a literal inside `rsx!` is
// parsed as a format string, so a brace in Java or C would start an
// interpolation. Every C name below is grepped from
// `crates/mps-core/include/rigid_body.h` (disaster_add_hail at 6244,
// disaster_apply_forces at 6330, fracture_mesh_body_enable_impact_damage at
// 8064, fracture_mesh_body_get_impact_damage at 8080,
// fracture_mesh_body_is_fractured at 8036,
// fracture_mesh_body_link_granular_debris at 8135, granular_create at 8220,
// granular_particle_count at 8255), every Java name is the `jni!` entry in
// `crates/mps-jni/src`, and every physical number is computed from
// `mps_formula::disasters` (G0 = 9.80665 m/s2, ice 917 kg/m3, air 1.225
// kg/m3, hail drag coefficient 0.47).

const HD_SCENE: &str = r##"// ⟦一个冰雹单元下方的一排四块断裂网格板|One row of four fracture-mesh panels under a hail cell⟧
long world = worldCreate(0, 0, 0);   // ⟦零重力：损伤账本只统计冰雹|zero gravity: the damage ledger is hail only⟧

// ⟦静态地面板，40 m x 40 m，顶面位于 y = 0|Static ground slab, 40 m x 40 m, top face at y = 0⟧
long ground = worldInsertCollider(world, colliderBuilderBuild(
        colliderBuilderCreateObb(0, -0.5, 0, 20, 0.5, 20, 0, 0, 0, 1)));
if (ground < 0) throw new IllegalStateException("ground: " + abiLastErrorCode());

// ⟦FractureMaterial：五个 double，顺序与 JNI 入口读取它们的顺序一致|FractureMaterial: five doubles in the order the JNI entry reads them⟧
MemorySegment material = arena.allocate(40);
material.set(ValueLayout.JAVA_DOUBLE, 0, 50e9);        // ⟦youngs_modulus (Pa)|youngs_modulus (Pa)⟧
material.set(ValueLayout.JAVA_DOUBLE, 8, 0.25);        // ⟦poisson_ratio|poisson_ratio⟧
material.set(ValueLayout.JAVA_DOUBLE, 16, 1.2e6);      // ⟦fracture_toughness|fracture_toughness⟧
material.set(ValueLayout.JAVA_DOUBLE, 24, 120.0);      // ⟦surface_energy|surface_energy⟧
material.set(ValueLayout.JAVA_DOUBLE, 32, 2500.0);     // ⟦density (kg/m3)|density (kg/m3)⟧

int[] panels = new int[4];
MemorySegment seeds = arena.allocate(24L * 216);       // ⟦216 个 Vec3 种子，体局部坐标|216 Vec3 seeds, body-local⟧
MemorySegment outId = arena.allocate(4);               // ⟦u32 输出槽|u32 out slot⟧

for (int p = 0; p < 4; p++) {
    // ⟦沿 2 m 宽度方向 12 个种子，沿 3 m 深度方向 18 个，位于中平面|12 seeds across the 2 m width, 18 along the 3 m depth, on the mid-plane⟧
    for (int s = 0; s < 216; s++) {
        int ix = s % 12, iz = s / 12;
        seeds.set(ValueLayout.JAVA_DOUBLE, 24L * s,      -1.0 + 2.0 * (ix + 0.5) / 12.0);
        seeds.set(ValueLayout.JAVA_DOUBLE, 24L * s + 8,   0.0);
        seeds.set(ValueLayout.JAVA_DOUBLE, 24L * s + 16, -1.5 + 3.0 * (iz + 0.5) / 18.0);
    }

    long raw = fractureMeshBodyCreateWithVoronoi(world,
            1 /* ⟦Cuboid|Cuboid⟧ */, 1.0, 0.04, 1.5, 0,          // ⟦半尺寸：2 m x 0.08 m x 3 m|half extents: 2 m x 0.08 m x 3 m⟧
            -4.5 + p * 3.0, 0.04, 0,                    // ⟦平放，底面接触地面|laid flat, bottom face on the ground⟧
            -1.0, -0.04, -1.5, 1.0, 0.04, 1.5,          // ⟦切割的局部边界|local bounds of the cut⟧
            seeds.address(), 216, material.address(),
            1 /* ⟦connect_fragments|connect_fragments⟧ */, 0.05 /* ⟦edge_shrink|edge_shrink⟧ */);
    // ⟦该入口在失败时返回 u32::MAX，因此 Java 的 long 为 4294967295|This entry answers u32::MAX on failure, so the Java long is 4294967295⟧
    if (raw == 0xFFFFFFFFL) throw new IllegalStateException("panel: " + abiLastErrorCode());
    panels[p] = (int) raw;                              // ⟦其他每个入口都接收 int id|every other entry takes an int id⟧

    // ⟦逐板账本：每 N s 的损伤，以及使该体断裂的损伤值|Per-panel ledger: damage per N s, and the damage value that fractures the body⟧
    if (!fractureMeshBodyEnableImpactDamage(world, panels[p], 1.0e-4, 1.0))
        throw new IllegalStateException("impact damage: " + abiLastErrorCode());
}

// ⟦一个冰雹单元：7.5 m 圆盘，每 m2 每秒预期 100 次撞击，6 cm 冰雹|One hail cell: a 7.5 m disc, 100 expected impacts per m2 per second, 6 cm stones⟧
if (disasterAddHail(world, 0, 0, 0, 7.5, 100.0, 0.03, outId.address()) != 0)
    throw new IllegalStateException("hail: " + abiLastErrorCode());
int hail = outId.get(ValueLayout.JAVA_INT, 0);"##;

const HD_FORMULA: &str = r##"use mps_formula::disasters::{
    hail_impulse, hail_kinetic_energy, hail_mass, hail_terminal_velocity, ICE_DENSITY,
};

let r = 0.03;                                                   // ⟦该单元的 hail_radius|the cell's hail_radius⟧
let m = hail_mass(r, ICE_DENSITY);                              // ⟦0.1037 kg|0.1037 kg⟧
let vt = hail_terminal_velocity(r, ICE_DENSITY, 1.225, 0.47);   // ⟦35.35 m/s|35.35 m/s⟧
let j = hail_impulse(m, vt);                                    // ⟦3.666 N s|3.666 N s⟧
let e = hail_kinetic_energy(m, vt);                             // ⟦64.8 J|64.8 J⟧

// ⟦核心冰雹路径对每颗冰雹调用同样的三个函数：质量来自|The core hail path calls the same three functions per stone: mass from⟧
// ⟦ICE_DENSITY，终端速度由调用方的空气密度和 0.47 计算，然后|ICE_DENSITY, terminal speed from the caller's air density and 0.47, then⟧
// ⟦质量乘以速度。世界重力不是其中任何一个的输入。|mass times speed. The world gravity is not an input to any of them.⟧"##;

const HD_READ: &str = r##"// ⟦读回：一个 f64 输出槽、一个布尔状态，以及一个独立的状态标志|The read-back: one f64 out slot, a boolean status, and a separate state flag⟧
MemorySegment damage = arena.allocate(8);

for (int p = 0; p < panels.length; p++) {
    if (!fractureMeshBodyGetImpactDamage(world, panels[p], damage.address()))
        throw new IllegalStateException("damage: " + abiLastErrorCode());

    double d = damage.get(ValueLayout.JAVA_DOUBLE, 0);
    boolean broken = fractureMeshBodyIsFractured(world, panels[p]);

    // ⟦断裂之后读取仍然合法：此时数值停在触发阈值|The read stays legal after the break: the value then stops at the trigger level⟧
    System.out.printf("panel %d: damage %.4f, ratio %.3f, broken %b%n",
            p, d, d / 1.0, broken);
}"##;

const HD_STATS: &str = r##"// ⟦每秒一行：四块板各自损伤比的平均值|One row per second: the mean of the four per-panel damage ratios⟧
MemorySegment damage = arena.allocate(8);
MemorySegment outBodies = arena.allocate(4);    // ⟦u32：承受风力的体数量|u32: bodies that received wind force⟧
MemorySegment outImpacts = arena.allocate(4);   // ⟦u32：本次调用中的冰雹冲量数|u32: hail impulses in this call⟧

for (int f = 0; f < 600; f++) {
    if (disasterAdvance(world, 1.0 / 60.0) != 0)
        throw new IllegalStateException("advance: " + abiLastErrorCode());
    if (disasterApplyForces(world, 1.225, 1.0, 6.0, 1.0 / 60.0, 1,
            outBodies.address(), outImpacts.address()) != 0)
        throw new IllegalStateException("apply: " + abiLastErrorCode());
    worldStep(world, 1.0 / 60.0);

    if (f % 60 != 0) continue;

    double sum = 0.0;
    int broken = 0;
    for (int p = 0; p < panels.length; p++) {
        if (!fractureMeshBodyGetImpactDamage(world, panels[p], damage.address()))
            throw new IllegalStateException("damage: " + abiLastErrorCode());
        sum += damage.get(ValueLayout.JAVA_DOUBLE, 0);   // ⟦阈值为 1.0，因此这就是比值|threshold is 1.0, so this is the ratio⟧
        if (fractureMeshBodyIsFractured(world, panels[p])) broken++;
    }
    System.out.printf("t=%4.1f s mean ratio %.3f, broken %d, impacts %d%n",
            f / 60.0, sum / panels.length, broken,
            outImpacts.get(ValueLayout.JAVA_INT, 0));
}"##;

const HD_DEBRIS: &str = r##"// ⟦一个没有初始颗粒的 DEM 体：它存在的目的就是接收小碎片|A DEM body with no initial grains: it exists to receive the small pieces⟧
long debrisId = softGranularCreate(world, 0, 0, 0,   // ⟦重力为零，与世界相同|gravity zero, like the world⟧
        0.02,            // ⟦particle_radius (m)|particle_radius (m)⟧
        900.0,           // ⟦normal_stiffness (N/m)|normal_stiffness (N/m)⟧
        0.6,             // ⟦normal_damping (N*s/m)|normal_damping (N*s/m)⟧
        0.65,            // ⟦friction|friction⟧
        0.35);           // ⟦tangential_damping，0..1|tangential_damping, 0..1⟧
if (debrisId < 0) throw new IllegalStateException("debris: " + abiLastErrorCode());
int debris = (int) debrisId;

// ⟦在任何触发之前链接每块板：断裂运行时才读取该路由|Link every panel before any trigger: the route is read when the fracture runs⟧
for (int p = 0; p < panels.length; p++)
    if (!fractureMeshBodyLinkGranularDebris(world, panels[p], debris,
            0.12,        // ⟦size_threshold：最大碎片半尺寸，单位米|size_threshold: largest fragment half-extent, metres⟧
            0.0005,      // ⟦grain_mass (kg)，由调用方选择|grain_mass (kg), caller-chosen⟧
            0.02))       // ⟦grain_radius (m)，与 DEM 体相同的半径|grain_radius (m), the same radius as the DEM body⟧
        throw new IllegalStateException("debris link: " + abiLastErrorCode());

// ⟦在颗粒 id 槽中传 -1 即可解除链接；其余参数随后被忽略|Unlink with -1 in the granular slot; the remaining arguments are then ignored⟧
// ⟦fractureMeshBodyLinkGranularDebris(world, panels[0], -1, 0.0, 0.0, 0.0);|fractureMeshBodyLinkGranularDebris(world, panels[0], -1, 0.0, 0.0, 0.0);⟧

// ⟦断裂之后：该体接收了多少个颗粒|After the breaks: how many grains the body received⟧
System.out.printf("grains in the debris body: %d%n",
        softGranularParticleCount(world, debris));"##;

const HD_ALL: &str = r##"// ⟦完整场景：四块板、一个冰雹单元、600 步，每秒输出损伤统计。|Complete scene: four panels, one hail cell, 600 steps, damage statistics each second.⟧
public static void main(String[] args) {
    System.load(args[0]);                              // ⟦libmps.so / mps.dll / libmps.dylib|libmps.so / mps.dll / libmps.dylib⟧

    long world = worldCreate(0, 0, 0);                 // ⟦零重力：冰雹载荷就是整个账本|zero gravity: hail load is the whole ledger⟧

    try (Arena arena = Arena.ofConfined()) {
        // ⟦1. 静态地面，40 m x 40 m，顶面位于 y = 0|1. Static ground, 40 m x 40 m, top face at y = 0⟧
        long ground = worldInsertCollider(world, colliderBuilderBuild(
                colliderBuilderCreateObb(0, -0.5, 0, 20, 0.5, 20, 0, 0, 0, 1)));
        if (ground < 0) throw new IllegalStateException("ground: " + abiLastErrorCode());

        // ⟦2. 接收小碎片的 DEM 体|2. The DEM body that receives the small fragments⟧
        long debrisId = softGranularCreate(world, 0, 0, 0, 0.02, 900.0, 0.6, 0.65, 0.35);
        if (debrisId < 0) throw new IllegalStateException("debris: " + abiLastErrorCode());
        int debris = (int) debrisId;

        // ⟦3. 四块 2 m x 0.08 m x 3 m 的板，每块切成 216 个 Voronoi 单元|3. Four 2 m x 0.08 m x 3 m panels, each cut into 216 Voronoi cells⟧
        MemorySegment material = arena.allocate(40);
        material.set(ValueLayout.JAVA_DOUBLE, 0, 50e9);        // ⟦youngs_modulus (Pa)|youngs_modulus (Pa)⟧
        material.set(ValueLayout.JAVA_DOUBLE, 8, 0.25);        // ⟦poisson_ratio|poisson_ratio⟧
        material.set(ValueLayout.JAVA_DOUBLE, 16, 1.2e6);      // ⟦fracture_toughness|fracture_toughness⟧
        material.set(ValueLayout.JAVA_DOUBLE, 24, 120.0);      // ⟦surface_energy|surface_energy⟧
        material.set(ValueLayout.JAVA_DOUBLE, 32, 2500.0);     // ⟦density (kg/m3)|density (kg/m3)⟧

        int[] panels = new int[4];
        MemorySegment seeds = arena.allocate(24L * 216);
        for (int p = 0; p < 4; p++) {
            for (int s = 0; s < 216; s++) {
                int ix = s % 12, iz = s / 12;
                seeds.set(ValueLayout.JAVA_DOUBLE, 24L * s,      -1.0 + 2.0 * (ix + 0.5) / 12.0);
                seeds.set(ValueLayout.JAVA_DOUBLE, 24L * s + 8,   0.0);
                seeds.set(ValueLayout.JAVA_DOUBLE, 24L * s + 16, -1.5 + 3.0 * (iz + 0.5) / 18.0);
            }
            long raw = fractureMeshBodyCreateWithVoronoi(world,
                    1 /* ⟦Cuboid|Cuboid⟧ */, 1.0, 0.04, 1.5, 0,
                    -4.5 + p * 3.0, 0.04, 0,
                    -1.0, -0.04, -1.5, 1.0, 0.04, 1.5,
                    seeds.address(), 216, material.address(), 1, 0.05);
            if (raw == 0xFFFFFFFFL)
                throw new IllegalStateException("panel: " + abiLastErrorCode());
            panels[p] = (int) raw;

            // ⟦账本在第一步之前安装；没有禁用入口|The ledger is installed before the first step; there is no disable entry⟧
            if (!fractureMeshBodyEnableImpactDamage(world, panels[p], 1.0e-4, 1.0))
                throw new IllegalStateException("impact damage: " + abiLastErrorCode());
            if (!fractureMeshBodyLinkGranularDebris(world, panels[p], debris, 0.12, 0.0005, 0.02))
                throw new IllegalStateException("debris link: " + abiLastErrorCode());
        }

        // ⟦4. 横跨这一排的一个冰雹单元：7.5 m 圆盘，每 m2 每秒 100 次撞击，|4. One hail cell over the row: 7.5 m disc, 100 impacts per m2 per second, 6 cm stones⟧
        MemorySegment outId = arena.allocate(4);
        if (disasterAddHail(world, 0, 0, 0, 7.5, 100.0, 0.03, outId.address()) != 0)
            throw new IllegalStateException("hail: " + abiLastErrorCode());
        int hail = outId.get(ValueLayout.JAVA_INT, 0);

        // ⟦5. 600 帧，每帧 1/60 s；每秒输出一行统计|5. 600 frames of 1/60 s; a statistics line every second⟧
        MemorySegment damage = arena.allocate(8);
        MemorySegment outBodies = arena.allocate(4);
        MemorySegment outImpacts = arena.allocate(4);
        double dt = 1.0 / 60.0;

        for (int f = 0; f < 600; f++) {
            if (disasterAdvance(world, dt) != 0)
                throw new IllegalStateException("advance: " + abiLastErrorCode());
            if (disasterApplyForces(world, 1.225, 1.0, 6.0, dt, 1,
                    outBodies.address(), outImpacts.address()) != 0)
                throw new IllegalStateException("apply: " + abiLastErrorCode());
            worldStep(world, dt);

            if (f % 60 != 0) continue;

            double sum = 0.0;
            int broken = 0;
            for (int p = 0; p < 4; p++) {
                if (!fractureMeshBodyGetImpactDamage(world, panels[p], damage.address()))
                    throw new IllegalStateException("damage: " + abiLastErrorCode());
                sum += damage.get(ValueLayout.JAVA_DOUBLE, 0);
                if (fractureMeshBodyIsFractured(world, panels[p])) broken++;
            }
            System.out.printf("t=%4.1f s mean ratio %.3f, broken %d, impacts %d, grains %d%n",
                    f * dt, sum / 4.0, broken,
                    outImpacts.get(ValueLayout.JAVA_INT, 0),
                    softGranularParticleCount(world, debris));
        }

        // ⟦拆除：先移除源，最后销毁世界|Tear down: the source first, the world last⟧
        if (disasterRemove(world, hail) != 0)
            throw new IllegalStateException("remove: " + abiLastErrorCode());
    } finally {
        worldDestroy(world);
    }
}"##;

const HD_ALL_C: &str = r##"/* ⟦hail.c -- 一个冰雹单元下方的四块断裂板，600 帧。|hail.c -- four fracture panels under one hail cell, 600 frames.⟧
   ⟦构建：cc hail.c -I crates/mps-core/include -L target/release -lmps -lm|Build: cc hail.c -I crates/mps-core/include -L target/release -lmps -lm⟧ */
#include <stdint.h>
#include <stdio.h>

#include "rigid_body.h"

#define DT (1.0 / 60.0)

int main(void) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, 0.0, 0.0 });
    uint32_t panels[4], debris = 0, hail = 0;
    uint32_t out_bodies = 0, out_impacts = 0;
    double damage = 0.0;

    if (world == NULL) goto fail;

    /* ⟦1. 静态地面，40 m x 40 m，顶面位于 y = 0。|1. Static ground, 40 m x 40 m, top face at y = 0.⟧ */
    if (world_insert_collider(world, collider_builder_build(
            collider_builder_create_obb(
                (struct Obb){ { 0.0, -0.5, 0.0 }, { 20.0, 0.5, 20.0 },
                              { 0.0, 0.0, 0.0, 1.0 } }))) == 0)
        goto fail;

    /* ⟦2. 接收小碎片的 DEM 体。|2. The DEM body that receives the small fragments.⟧ */
    debris = granular_create(world, (struct Vec3){ 0.0, 0.0, 0.0 },
                             0.02, 900.0, 0.6, 0.65, 0.35);
    if (debris == UINT32_MAX) goto fail;

    /* ⟦3. 四块 2 m x 0.08 m x 3 m 的板，每块切成 216 个 Voronoi 单元。|3. Four 2 m x 0.08 m x 3 m panels, each cut into 216 Voronoi cells.⟧ */
    struct FractureMaterial material = { 50e9, 0.25, 1.2e6, 120.0, 2500.0 };

    struct Vec3 seeds[216];
    for (int s = 0; s < 216; s++) {
        int ix = s % 12, iz = s / 12;
        seeds[s].x = -1.0 + 2.0 * (ix + 0.5) / 12.0;
        seeds[s].y = 0.0;
        seeds[s].z = -1.5 + 3.0 * (iz + 0.5) / 18.0;
    }

    struct ShapeDesc shape = { 1 /* ⟦ShapeType_Cuboid|ShapeType_Cuboid⟧ */, 1.0, 0.04, 1.5, 0.0 };
    for (int p = 0; p < 4; p++) {
        panels[p] = fracture_mesh_body_create_with_voronoi(
            world, shape, (struct Vec3){ -4.5 + p * 3.0, 0.04, 0.0 },
            (struct Vec3){ -1.0, -0.04, -1.5 }, (struct Vec3){ 1.0, 0.04, 1.5 },
            seeds, 216, material, Bool_TRUE, 0.05);
        if (panels[p] == UINT32_MAX) goto fail;

        /* ⟦账本在第一步之前安装；没有禁用入口。|The ledger is installed before the first step; there is no disable entry.⟧ */
        if (!fracture_mesh_body_enable_impact_damage(world, panels[p], 1.0e-4, 1.0)._0)
            goto fail;
        if (!fracture_mesh_body_link_granular_debris(world, panels[p], debris,
                                                     0.12, 0.0005, 0.02)._0)
            goto fail;
    }

    /* ⟦4. 横跨这一排的一个冰雹单元：7.5 m 圆盘，每 m2 每秒 100 次撞击，|4. One hail cell over the row: 7.5 m disc, 100 impacts per m2 per second,⟧
          ⟦6 cm 冰雹。|6 cm stones.⟧ */
    if (disaster_add_hail(world, (struct Vec3){ 0.0, 0.0, 0.0 },
                          7.5, 100.0, 0.03, &hail) != ERR_OK)
        goto fail;

    /* ⟦5. 600 帧，每帧 1/60 s；每秒输出一行统计。|5. 600 frames of 1/60 s; a statistics line every second.⟧ */
    for (int f = 0; f < 600; f++) {
        if (disaster_advance(world, DT) != ERR_OK) goto fail;
        if (disaster_apply_forces(world, 1.225, 1.0, 6.0, DT, Bool_TRUE,
                                  &out_bodies, &out_impacts) != ERR_OK)
            goto fail;
        world_step(world, DT);

        if (f % 60 != 0) continue;

        double sum = 0.0;
        int broken = 0;
        for (int p = 0; p < 4; p++) {
            if (!fracture_mesh_body_get_impact_damage(world, panels[p], &damage)._0)
                goto fail;
            sum += damage;
            if (fracture_mesh_body_is_fractured(world, panels[p])._0) broken++;
        }
        printf("t=%4.1f s mean ratio %.3f, broken %d, impacts %u, grains %u\n",
               f * DT, sum / 4.0, broken, out_impacts,
               granular_particle_count(world, debris));
    }

    /* ⟦拆除：先移除源，最后销毁世界。|Tear down: the source first, the world last.⟧ */
    if (disaster_remove(world, hail) != ERR_OK) goto fail;

    world_destroy(world);
    return 0;

fail:
    fprintf(stderr, "hail: %s\n", last_error_message());
    if (world != NULL) world_destroy(world);
    return 1;
}"##;

// Java 22 FFM: the same scene, every rigid-body entry resolved by its C symbol.
const HD_ALL_FFM: &str = r##"package org.polaris2023.mps;

import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

/** ⟦没有绑定层的完整冰雹场景。|The complete hail scene with no binding layer.⟧ */
public final class HailFfm {
    private static final Linker LINKER = Linker.nativeLinker();

    private static final MemoryLayout VEC3 = MemoryLayout.structLayout(
            JAVA_DOUBLE.withName("x"), JAVA_DOUBLE.withName("y"), JAVA_DOUBLE.withName("z"));
    private static final MemoryLayout QUAT = MemoryLayout.structLayout(
            JAVA_DOUBLE.withName("i"), JAVA_DOUBLE.withName("j"),
            JAVA_DOUBLE.withName("k"), JAVA_DOUBLE.withName("w"));
    private static final MemoryLayout OBB = MemoryLayout.structLayout(
            VEC3.withName("center"), VEC3.withName("half_extents"), QUAT.withName("rotation"));
    // ⟦struct ShapeDesc：u32 shape_type，4 字节填充后是四个 f64，共 40 字节。|struct ShapeDesc: u32 shape_type, four f64 after the 4-byte pad = 40 bytes.⟧
    private static final MemoryLayout SHAPE = MemoryLayout.structLayout(
            JAVA_INT.withName("shape_type"), MemoryLayout.paddingLayout(4),
            JAVA_DOUBLE.withName("a"), JAVA_DOUBLE.withName("b"),
            JAVA_DOUBLE.withName("c"), JAVA_DOUBLE.withName("d"));
    // ⟦struct FractureMaterial：五个 f64，40 字节。|struct FractureMaterial: five f64, 40 bytes.⟧
    private static final MemoryLayout MATERIAL = MemoryLayout.structLayout(
            JAVA_DOUBLE.withName("youngs_modulus"), JAVA_DOUBLE.withName("poisson_ratio"),
            JAVA_DOUBLE.withName("fracture_toughness"), JAVA_DOUBLE.withName("surface_energy"),
            JAVA_DOUBLE.withName("density"));

    private static MethodHandle fn(SymbolLookup lib, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(), fd);
    }

    private static MemorySegment vec(Arena arena, double x, double y, double z) {
        MemorySegment v = arena.allocate(VEC3);
        v.set(JAVA_DOUBLE, 0, x);
        v.set(JAVA_DOUBLE, 8, y);
        v.set(JAVA_DOUBLE, 16, z);
        return v;
    }

    public static void main(String[] args) throws Throwable {
        try (Arena arena = Arena.ofConfined()) {
            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(args[0]), arena);

            MethodHandle supports = fn(lib, "abi_supports_ffm", FunctionDescriptor.of(JAVA_BYTE));
            if ((byte) supports.invokeExact() != 1)
                throw new IllegalStateException("cdylib reports no FFM surface");

            MethodHandle worldCreate = fn(lib, "world_create", FunctionDescriptor.of(ADDRESS, VEC3));
            MethodHandle worldDestroy = fn(lib, "world_destroy", FunctionDescriptor.ofVoid(ADDRESS));
            MethodHandle worldStep = fn(lib, "world_step",
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_DOUBLE));
            MethodHandle insertCollider = fn(lib, "world_insert_collider",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle obbBuilder = fn(lib, "collider_builder_create_obb",
                    FunctionDescriptor.of(ADDRESS, OBB));
            MethodHandle colliderBuild = fn(lib, "collider_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle granularCreate = fn(lib, "granular_create",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, VEC3, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE));
            MethodHandle voronoi = fn(lib, "fracture_mesh_body_create_with_voronoi",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, SHAPE, VEC3, VEC3, VEC3,
                            ADDRESS, JAVA_INT, MATERIAL, JAVA_BYTE, JAVA_DOUBLE));
            MethodHandle enableDamage = fn(lib, "fracture_mesh_body_enable_impact_damage",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT, JAVA_DOUBLE, JAVA_DOUBLE));
            MethodHandle linkDebris = fn(lib, "fracture_mesh_body_link_granular_debris",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT, JAVA_INT,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE));
            MethodHandle addHail = fn(lib, "disaster_add_hail",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, VEC3, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, ADDRESS));
            MethodHandle advance = fn(lib, "disaster_advance",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_DOUBLE));
            MethodHandle applyForces = fn(lib, "disaster_apply_forces",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_BYTE, ADDRESS, ADDRESS));
            MethodHandle getDamage = fn(lib, "fracture_mesh_body_get_impact_damage",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT, ADDRESS));
            MethodHandle isFractured = fn(lib, "fracture_mesh_body_is_fractured",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT));
            MethodHandle particleCount = fn(lib, "granular_particle_count",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT));
            MethodHandle remove = fn(lib, "disaster_remove",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT));
            MethodHandle lastError = fn(lib, "last_error_code", FunctionDescriptor.of(JAVA_INT));

            MemorySegment world = (MemorySegment) worldCreate.invokeExact(vec(arena, 0.0, 0.0, 0.0));
            if (world.address() == 0) throw new IllegalStateException("world_create");
            try {
                // ⟦1. 静态地面，40 m x 40 m，顶面位于 y = 0。|1. Static ground, 40 m x 40 m, top face at y = 0.⟧
                MemorySegment groundObb = arena.allocate(OBB);
                groundObb.set(JAVA_DOUBLE, 0, 0.0);
                groundObb.set(JAVA_DOUBLE, 8, -0.5);
                groundObb.set(JAVA_DOUBLE, 16, 0.0);
                groundObb.set(JAVA_DOUBLE, 24, 20.0);
                groundObb.set(JAVA_DOUBLE, 32, 0.5);
                groundObb.set(JAVA_DOUBLE, 40, 20.0);
                groundObb.set(JAVA_DOUBLE, 48, 0.0);
                groundObb.set(JAVA_DOUBLE, 56, 0.0);
                groundObb.set(JAVA_DOUBLE, 64, 0.0);
                groundObb.set(JAVA_DOUBLE, 72, 1.0);
                long ground = (long) insertCollider.invokeExact(world,
                        (MemorySegment) colliderBuild.invokeExact(
                                (MemorySegment) obbBuilder.invokeExact(groundObb)));
                if (ground == 0L) throw new IllegalStateException("ground");

                // ⟦2. 接收小碎片的 DEM 体。|2. The DEM body that receives the small fragments.⟧
                int debris = (int) granularCreate.invokeExact(world, vec(arena, 0.0, 0.0, 0.0),
                        0.02, 900.0, 0.6, 0.65, 0.35);
                if (debris == -1) throw new IllegalStateException("debris");

                // ⟦3. 四块 2 m x 0.08 m x 3 m 的板，每块切成 216 个 Voronoi 单元。|3. Four 2 m x 0.08 m x 3 m panels, each cut into 216 Voronoi cells.⟧
                MemorySegment material = arena.allocate(MATERIAL);
                material.set(JAVA_DOUBLE, 0, 50e9);        // ⟦youngs_modulus (Pa)|youngs_modulus (Pa)⟧
                material.set(JAVA_DOUBLE, 8, 0.25);        // ⟦poisson_ratio|poisson_ratio⟧
                material.set(JAVA_DOUBLE, 16, 1.2e6);      // ⟦fracture_toughness|fracture_toughness⟧
                material.set(JAVA_DOUBLE, 24, 120.0);      // ⟦surface_energy|surface_energy⟧
                material.set(JAVA_DOUBLE, 32, 2500.0);     // ⟦density (kg/m3)|density (kg/m3)⟧

                MemorySegment shape = arena.allocate(SHAPE);
                shape.set(JAVA_INT, 0, 1);                 // ⟦ShapeType_Cuboid|ShapeType_Cuboid⟧
                shape.set(JAVA_DOUBLE, 8, 1.0);            // ⟦半尺寸，2 m x 0.08 m x 3 m|half extents, 2 m x 0.08 m x 3 m⟧
                shape.set(JAVA_DOUBLE, 16, 0.04);
                shape.set(JAVA_DOUBLE, 24, 1.5);

                int[] panels = new int[4];
                MemorySegment seeds = arena.allocate(24L * 216);
                for (int p = 0; p < 4; p++) {
                    for (int s = 0; s < 216; s++) {
                        int ix = s % 12, iz = s / 12;
                        seeds.set(JAVA_DOUBLE, 24L * s,      -1.0 + 2.0 * (ix + 0.5) / 12.0);
                        seeds.set(JAVA_DOUBLE, 24L * s + 8,   0.0);
                        seeds.set(JAVA_DOUBLE, 24L * s + 16, -1.5 + 3.0 * (iz + 0.5) / 18.0);
                    }
                    int raw = (int) voronoi.invokeExact(world, shape,
                            vec(arena, -4.5 + p * 3.0, 0.04, 0.0),
                            vec(arena, -1.0, -0.04, -1.5),
                            vec(arena, 1.0, 0.04, 1.5),
                            seeds, 216, material, (byte) 1, 0.05);
                    if (raw == -1) throw new IllegalStateException("panel " + p);
                    panels[p] = raw;

                    // ⟦账本在第一步之前安装；没有禁用入口。|The ledger is installed before the first step; there is no disable entry.⟧
                    if ((byte) enableDamage.invokeExact(world, panels[p], 1.0e-4, 1.0) == 0)
                        throw new IllegalStateException("impact damage " + p);
                    if ((byte) linkDebris.invokeExact(world, panels[p], debris, 0.12, 0.0005, 0.02) == 0)
                        throw new IllegalStateException("debris link " + p);
                }

                // ⟦4. 横跨这一排的一个冰雹单元：7.5 m 圆盘，每 m2 每秒 100 次撞击。|4. One hail cell over the row: 7.5 m disc, 100 impacts per m2 per second.⟧
                MemorySegment outId = arena.allocate(4);
                if ((byte) addHail.invokeExact(world, vec(arena, 0.0, 0.0, 0.0),
                        7.5, 100.0, 0.03, outId) != 0)
                    throw new IllegalStateException("hail");
                int hail = outId.get(JAVA_INT, 0);

                // ⟦5. 600 帧，每帧 1/60 s；每秒输出一行统计。|5. 600 frames of 1/60 s; a statistics line every second.⟧
                MemorySegment damage = arena.allocate(8);
                MemorySegment outBodies = arena.allocate(4);
                MemorySegment outImpacts = arena.allocate(4);
                double dt = 1.0 / 60.0;
                for (int f = 0; f < 600; f++) {
                    if ((byte) advance.invokeExact(world, dt) != 0)
                        throw new IllegalStateException("advance");
                    if ((byte) applyForces.invokeExact(world, 1.225, 1.0, 6.0, dt,
                            (byte) 1, outBodies, outImpacts) != 0)
                        throw new IllegalStateException("apply forces");
                    worldStep.invokeExact(world, dt);

                    if (f % 60 != 0) continue;

                    double sum = 0.0;
                    int broken = 0;
                    for (int p = 0; p < 4; p++) {
                        if ((byte) getDamage.invokeExact(world, panels[p], damage) == 0)
                            throw new IllegalStateException("damage " + p);
                        sum += damage.get(JAVA_DOUBLE, 0);   // ⟦阈值为 1.0：该比值|threshold 1.0: the ratio⟧
                        if ((byte) isFractured.invokeExact(world, panels[p]) != 0) broken++;
                    }
                    System.out.printf(
                            "t=%4.1f s mean ratio %.3f, broken %d, impacts %d, grains %d%n",
                            f * dt, sum / 4.0, broken,
                            outImpacts.get(JAVA_INT, 0),
                            (int) particleCount.invokeExact(world, debris));
                }

                // ⟦拆除：先移除源，最后销毁世界。|Tear down: the source first, the world last.⟧
                if ((byte) remove.invokeExact(world, hail) != 0)
                    throw new IllegalStateException("remove " + (int) lastError.invokeExact());
            } finally {
                worldDestroy.invokeExact(world);
            }
        }
    }
}"##;

const HD_ALL_RUST: &str = r##"// ⟦hail.rs -- 公共 C ABI 上的同一场景：`#[repr(C)]` 镜像|hail.rs -- the same scene on the public C ABI: `#[repr(C)]` mirrors of the⟧
// ⟦头文件的值类型，以及其导出的 `unsafe extern "C"` 声明。|header's value types and `unsafe extern "C"` declarations of its exports.⟧
use std::ffi::{c_char, c_void, CStr};

const DT: f64 = 1.0 / 60.0;

/// ⟦struct Vec3 { double x, y, z; }|struct Vec3 { double x, y, z; }⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct Vec3 { x: f64, y: f64, z: f64 }

/// ⟦struct Quat { double i, j, k, w; }|struct Quat { double i, j, k, w; }⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct Quat { i: f64, j: f64, k: f64, w: f64 }

/// ⟦struct Obb { Vec3 center; Vec3 half_extents; Quat rotation; }|struct Obb { Vec3 center; Vec3 half_extents; Quat rotation; }⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct Obb { center: Vec3, half_extents: Vec3, rotation: Quat }

/// ⟦struct Bool { uint8_t _0; } —— 一个字节，按值传入和返回。|struct Bool { uint8_t _0; } -- one byte, passed and returned by value.⟧
#[repr(C)]
struct Bool { _0: u8 }

/// ⟦struct ShapeDesc { uint32_t shape_type; double a, b, c, d; }|struct ShapeDesc { uint32_t shape_type; double a, b, c, d; }⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct ShapeDesc { shape_type: u32, a: f64, b: f64, c: f64, d: f64 }

/// ⟦struct FractureMaterial { double youngs_modulus, poisson_ratio, ...; }|struct FractureMaterial { double youngs_modulus, poisson_ratio, ...; }⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct FractureMaterial {
    youngs_modulus: f64,
    poisson_ratio: f64,
    fracture_toughness: f64,
    surface_energy: f64,
    density: f64,
}

const BOOL_TRUE: Bool = Bool { _0: 1 };

unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut c_void;
    fn world_destroy(world: *mut c_void);
    fn world_step(world: *mut c_void, delta_seconds: f64);

    fn collider_builder_create_obb(obb: Obb) -> *mut c_void;
    fn collider_builder_build(builder: *mut c_void) -> *mut c_void;
    fn world_insert_collider(world: *mut c_void, collider: *mut c_void) -> u64;

    fn granular_create(
        world: *mut c_void,
        gravity: Vec3,
        particle_radius: f64,
        normal_stiffness: f64,
        normal_damping: f64,
        friction: f64,
        tangential_damping: f64,
    ) -> u32;
    fn granular_particle_count(world: *const c_void, id: u32) -> u32;

    fn fracture_mesh_body_create_with_voronoi(
        world: *mut c_void,
        shape: ShapeDesc,
        translation: Vec3,
        aabb_min: Vec3,
        aabb_max: Vec3,
        seeds: *const Vec3,
        seed_count: u32,
        material: FractureMaterial,
        connect_fragments: Bool,
        edge_shrink: f64,
    ) -> u32;
    fn fracture_mesh_body_enable_impact_damage(
        world: *mut c_void,
        id: u32,
        scale: f64,
        threshold: f64,
    ) -> Bool;
    fn fracture_mesh_body_link_granular_debris(
        world: *mut c_void,
        id: u32,
        granular_id: u32,
        size_threshold: f64,
        grain_mass: f64,
        grain_radius: f64,
    ) -> Bool;
    fn fracture_mesh_body_get_impact_damage(
        world: *mut c_void,
        id: u32,
        out_damage: *mut f64,
    ) -> Bool;
    fn fracture_mesh_body_is_fractured(world: *mut c_void, id: u32) -> Bool;

    fn disaster_add_hail(
        world: *mut c_void,
        center: Vec3,
        radius: f64,
        intensity: f64,
        hail_radius: f64,
        out_id: *mut u32,
    ) -> u8;
    fn disaster_advance(world: *mut c_void, dt: f64) -> u8;
    fn disaster_apply_forces(
        world: *mut c_void,
        air_density: f64,
        drag_coefficient: f64,
        reference_area: f64,
        dt: f64,
        wake_up: Bool,
        out_body_count: *mut u32,
        out_impact_count: *mut u32,
    ) -> u8;
    fn disaster_remove(world: *mut c_void, id: u32) -> u8;

    fn last_error_code() -> u32;
    fn last_error_message() -> *const c_char;
}

/// ⟦C ABI 通过线程局部错误槽报告失败，绝不 panic。|The C ABI reports failure through the thread-local error slot, never a panic.⟧
fn fail(context: &str) -> ! {
    let code = unsafe { last_error_code() };
    let message = unsafe { CStr::from_ptr(last_error_message()) };
    panic!("{context}: {} (code {code})", message.to_string_lossy());
}

fn main() {
    unsafe {
        // ⟦零重力：冰雹载荷就是整个账本。|Zero gravity: the hail load is the whole ledger.⟧
        let world = world_create(Vec3 { x: 0.0, y: 0.0, z: 0.0 });
        if world.is_null() {
            fail("world_create");
        }

        // ⟦1. 静态地面，40 m x 40 m，顶面位于 y = 0。|1. Static ground, 40 m x 40 m, top face at y = 0.⟧
        let slab = Obb {
            center: Vec3 { x: 0.0, y: -0.5, z: 0.0 },
            half_extents: Vec3 { x: 20.0, y: 0.5, z: 20.0 },
            rotation: Quat { i: 0.0, j: 0.0, k: 0.0, w: 1.0 },
        };
        if world_insert_collider(
            world,
            collider_builder_build(collider_builder_create_obb(slab)),
        ) == 0
        {
            fail("ground");
        }

        // ⟦2. 接收小碎片的 DEM 体。|2. The DEM body that receives the small fragments.⟧
        let debris = granular_create(
            world,
            Vec3 { x: 0.0, y: 0.0, z: 0.0 },
            0.02,
            900.0,
            0.6,
            0.65,
            0.35,
        );
        if debris == u32::MAX {
            fail("debris");
        }

        // ⟦3. 四块 2 m x 0.08 m x 3 m 的板，每块切成 216 个 Voronoi 单元。|3. Four 2 m x 0.08 m x 3 m panels, each cut into 216 Voronoi cells.⟧
        let material = FractureMaterial {
            youngs_modulus: 50e9,
            poisson_ratio: 0.25,
            fracture_toughness: 1.2e6,
            surface_energy: 120.0,
            density: 2500.0,
        };

        let mut seeds = [Vec3 { x: 0.0, y: 0.0, z: 0.0 }; 216];
        for (s, seed) in seeds.iter_mut().enumerate() {
            let (ix, iz) = (s % 12, s / 12);
            seed.x = -1.0 + 2.0 * (ix as f64 + 0.5) / 12.0;
            seed.y = 0.0;
            seed.z = -1.5 + 3.0 * (iz as f64 + 0.5) / 18.0;
        }

        let shape = ShapeDesc { shape_type: 1 /* ⟦Cuboid|Cuboid⟧ */, a: 1.0, b: 0.04, c: 1.5, d: 0.0 };
        let mut panels = [0u32; 4];
        for p in 0..4 {
            panels[p] = fracture_mesh_body_create_with_voronoi(
                world,
                shape,
                Vec3 { x: -4.5 + p as f64 * 3.0, y: 0.04, z: 0.0 },
                Vec3 { x: -1.0, y: -0.04, z: -1.5 },
                Vec3 { x: 1.0, y: 0.04, z: 1.5 },
                seeds.as_ptr(),
                216,
                material,
                BOOL_TRUE, // ⟦connect_fragments|connect_fragments⟧
                0.05,      // ⟦edge_shrink|edge_shrink⟧
            );
            if panels[p] == u32::MAX {
                fail("panel");
            }

            // ⟦账本在第一步之前安装；没有禁用入口。|The ledger is installed before the first step; there is no disable entry.⟧
            if fracture_mesh_body_enable_impact_damage(world, panels[p], 1.0e-4, 1.0)._0 == 0 {
                fail("impact damage");
            }
            if fracture_mesh_body_link_granular_debris(
                world, panels[p], debris, 0.12, 0.0005, 0.02,
            )._0 == 0
            {
                fail("debris link");
            }
        }

        // ⟦4. 横跨这一排的一个冰雹单元：7.5 m 圆盘，每 m2 每秒 100 次撞击，|4. One hail cell over the row: 7.5 m disc, 100 impacts per m2 per⟧
        //    ⟦6 cm 冰雹。|second, 6 cm stones.⟧
        let mut hail = 0u32;
        if disaster_add_hail(
            world,
            Vec3 { x: 0.0, y: 0.0, z: 0.0 },
            7.5,
            100.0,
            0.03,
            &mut hail,
        ) != 0
        {
            fail("hail");
        }

        // ⟦5. 600 帧，每帧 1/60 s；每秒输出一行统计。|5. 600 frames of 1/60 s; a statistics line every second.⟧
        let mut out_bodies = 0u32;
        let mut out_impacts = 0u32;
        let mut damage = 0.0f64;

        for f in 0..600 {
            if disaster_advance(world, DT) != 0 {
                fail("advance");
            }
            if disaster_apply_forces(
                world,
                1.225,
                1.0,
                6.0,
                DT,
                BOOL_TRUE,
                &mut out_bodies,
                &mut out_impacts,
            ) != 0
            {
                fail("apply forces");
            }
            world_step(world, DT);

            if f % 60 != 0 {
                continue;
            }

            let mut sum = 0.0f64;
            let mut broken = 0usize;
            for p in 0..4 {
                if fracture_mesh_body_get_impact_damage(world, panels[p], &mut damage)._0 == 0 {
                    fail("damage");
                }
                sum += damage; // ⟦阈值为 1.0：该比值|threshold 1.0: the ratio⟧
                if fracture_mesh_body_is_fractured(world, panels[p])._0 != 0 {
                    broken += 1;
                }
            }
            println!(
                "t={:4.1} s mean ratio {:.3}, broken {broken}, impacts {out_impacts}, \
                 grains {}",
                f as f64 * DT,
                sum / 4.0,
                granular_particle_count(world, debris)
            );
        }

        // ⟦拆除：先移除源，最后销毁世界。|Tear down: the source first, the world last.⟧
        if disaster_remove(world, hail) != 0 {
            fail("remove");
        }

        world_destroy(world);
    }
}"##;

/// Hail damage statistics — a hail source over a row of fracture-mesh panels.
///
/// Prose lives in `i18n/locales/*.ftl` (`hd-*`); the code lives in the
/// constants above so a snippet can never be mangled by the i18n pipeline.
/// Every C entry named here is a line in the generated header, every Java
/// name is the matching `jni!` method, and the physical numbers come from the
/// formula crate rather than from the page.
pub fn HailTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-hail", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("hd-tag") } }
                h1 { class: "page-title", { t!("hd-title") } }
                p { class: "page-desc", { t!("hd-desc") } }
            }
            div { class: "page-index", "T·39" }
        }

        // ── Opening ─────────────────────────────────────────────────────
        div { class: "section-card",
            p { class: "p-lead", { t!("hd-intro") } }
        }

        // ── 1. The panels and the hail cell ─────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("hd-s1-title") } }
            p { class: "p-lead", { t!("hd-s1-p1") } }
            p { class: "p-muted", { t!("hd-s1-p2") } }
            p { class: "p-muted", { t!("hd-s1-p3") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(HD_SCENE) } } }
            }
        }

        // ── 2. What one stone carries ───────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("hd-s2-title") } }
            p { class: "p-lead", { t!("hd-s2-p1") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("hd-s2-t-h1") } }
                        th { { t!("hd-s2-t-h2") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("hd-s2-t-r1c1") } }
                            td { { t!("hd-s2-t-r1c2") } }
                        }
                        tr {
                            td { { t!("hd-s2-t-r2c1") } }
                            td { { t!("hd-s2-t-r2c2") } }
                        }
                        tr {
                            td { { t!("hd-s2-t-r3c1") } }
                            td { { t!("hd-s2-t-r3c2") } }
                        }
                        tr {
                            td { { t!("hd-s2-t-r4c1") } }
                            td { { t!("hd-s2-t-r4c2") } }
                        }
                        tr {
                            td { { t!("hd-s2-t-r5c1") } }
                            td { { t!("hd-s2-t-r5c2") } }
                        }
                        tr {
                            td { { t!("hd-s2-t-r6c1") } }
                            td { { t!("hd-s2-t-r6c2") } }
                        }
                        tr {
                            td { { t!("hd-s2-t-r7c1") } }
                            td { { t!("hd-s2-t-r7c2") } }
                        }
                        tr {
                            td { { t!("hd-s2-t-r8c1") } }
                            td { { t!("hd-s2-t-r8c2") } }
                        }
                    }
                }
            }
            p { class: "p-muted", { t!("hd-s2-p2") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(HD_FORMULA) } } }
            }
            p { class: "p-muted", { t!("hd-s2-p3") } }
        }

        // ── 3. The ledger and the read-back ─────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("hd-s3-title") } }
            p { class: "p-lead", { t!("hd-s3-p1") } }
            p { class: "p-muted", { t!("hd-s3-p2") } }
            p { class: "p-muted", { t!("hd-s3-p3") } }
            p { class: "p-muted", { t!("hd-s3-p4") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(HD_READ) } } }
            }
        }

        // ── 4. Aggregating the row over time ────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("hd-s4-title") } }
            p { class: "p-lead", { t!("hd-s4-p1") } }
            p { class: "p-muted", { t!("hd-s4-p2") } }
            p { class: "p-muted", { t!("hd-s4-p3") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(HD_STATS) } } }
            }
        }

        // ── 5. From fragments to grains ─────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("hd-s5-title") } }
            p { class: "p-lead", { t!("hd-s5-p1") } }
            p { class: "p-muted", { t!("hd-s5-p2") } }
            p { class: "p-muted", { t!("hd-s5-p3") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(HD_DEBRIS) } } }
            }
        }

        // ── 6. The complete damage scene ────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("hd-s6-title") } }
            p { class: "p-lead", { t!("hd-s6-p1") } }
            p { class: "p-muted", { t!("hd-s6-p2") } }
            div { class: "code-lang-group",
                // Four frames: the C ABI is the reference, the JNI and FFM hosts
                // reach the same exports, and the Rust host links them directly.
                pre { "data-lang": "c", code { { crate::code_loc::loc(HD_ALL_C) } } }
                pre { "data-lang": "jni", code { { crate::code_loc::loc(HD_ALL) } } }
                pre { "data-lang": "ffm", code { { crate::code_loc::loc(HD_ALL_FFM) } } }
                pre { "data-lang": "rust", code { { crate::code_loc::loc(HD_ALL_RUST) } } }
            }
        }

        }
    }
}
