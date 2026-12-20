use dioxus::prelude::*;
use dioxus_i18n::t;

// The snippets stay in module-level constants: a literal inside `rsx!` is parsed
// as a format string, so a brace in C or Java would start an interpolation.
// Every C name below is declared in the generated `rigid_body.h`; every JNI
// name is a published method of `MPSNative`, verified in `crates/mps-jni`.

const SR_S1_C: &str = r##"// ⟦没有特殊的软体-刚体方程：每个自由粒子获得一个动态|No special soft-rigid equation: every free particle gets one dynamic⟧
// ⟦RigidBody 加一个 Ball 碰撞体，世界求解普通接触。|RigidBody plus a Ball collider, and the world solves ordinary contacts.⟧
struct Bool on = soft_body_enable_collision(world, ball, 0.06, Bool_TRUE);
if (!on._0) {
    fprintf(stderr, "enable collision: %u\n", last_error_code());
    return 1;
}

// ⟦半径就是隔离距离：代理中心保持在|The radius is the stand-off: a proxy centre stays one radius outside a⟧
// ⟦刚体表面外一个半径处。被钉住的粒子没有代理，因此从不碰撞。|rigid surface. Pinned particles get no proxy, so they never collide.⟧
(void)soft_body_enable_collision(world, ball, 0.06, Bool_FALSE);

// ⟦先添加粒子，然后再次启用。重新启用会拆除旧的代理|Add particles first, then enable again. Re-enabling tears the old proxy⟧
// ⟦集合并为每个自由粒子重建一个代理；这就是文档记载的|set down and rebuilds one proxy per free particle; that is the documented⟧
// ⟦拓扑编辑后重新同步的方法。|way to re-sync after a topology edit.⟧
struct Bool resync = soft_body_enable_collision(world, sheet, 0.05, Bool_TRUE);
if (!resync._0) return 1;

// ⟦同一软体的代理通过碰撞组互相排除；其他软体|Same-body proxies exclude each other through collision groups; other soft⟧
// ⟦和组 0 的刚体碰撞体仍会击中它们。|bodies and group-0 rigid colliders still hit them.⟧
"##;

const SR_S2_C: &str = r##"// ⟦box() 是第 5 节的辅助函数：刚体加一个局部 OBB 碰撞体。|box() is the helper from section 5: body plus a local OBB collider.⟧
// ⟦三个各 0.5 kg 的动态盒子，以及一个七个粒子的软球，每粒子|Three dynamic boxes at 0.5 kg each, and a soft ball of seven particles at⟧
// ⟦0.02 kg：总计 0.14 kg，但每次接触只看到一个 0.02 kg 的代理。|0.02 kg each: 0.14 kg total, but each contact sees only one 0.02 kg proxy.⟧
RigidBodyHandleRaw lower  = box(world, 0.2, 0.5);
RigidBodyHandleRaw middle = box(world, 0.6, 0.5);
RigidBodyHandleRaw upper  = box(world, 1.0, 0.5);

if (!soft_body_enable_collision(world, ball, 0.06, Bool_TRUE)._0) return 1;

// ⟦逐粒子接触反力：对所有接触该粒子代理的活跃对|Per-particle contact reaction: the sum of total_impulse over every active⟧
// ⟦的 total_impulse 求和。空输出和容量 0 用于确定其大小。|pair touching that particle's proxy. Null outputs and capacity 0 size it.⟧
uint32_t n = soft_body_read_contact_force(world, ball, NULL, NULL, NULL, 0);
double fx[7] = {0}, fy[7] = {0}, fz[7] = {0};
if (n == 7) soft_body_read_contact_force(world, ball, fx, fy, fz, 7);

struct Vec3 before, after;
rigid_body_get_translation_out(world, upper, &before);
for (int frame = 0; frame < 300; frame++) world_step(world, 1.0 / 60.0);
rigid_body_get_translation_out(world, upper, &after);

// ⟦移动的盒子证明接触是双向的；该值是一步内|A moved box proves the contact is two-way; the value is the exchange of⟧
// ⟦的交换量，而不是标定过的力。|one step, not a calibrated force.⟧
printf("top box y: %.3f -> %.3f, ball contact fy: %.3f\n",
       before.y, after.y, fy[0]);
"##;

const SR_S3_C: &str = r##"// ⟦固定球体是无父体的碰撞体：它留在创建时的位置。|A fixed sphere is a parentless collider: it stays where it was built.⟧
struct Sphere sphere = { {1.6, 0.6, 0.0}, 0.5 };
world_insert_collider(world,
    collider_builder_build(collider_builder_create_sphere(sphere)));

// ⟦薄片是一个 8 x 8 的距离约束网格，四个角|The sheet is an 8 x 8 grid of distance constraints with four pinned⟧
// ⟦被钉住，首先构建；碰撞在所有粒子之后仅启用一次。|corners, built first; collision is enabled once, after every particle.⟧
if (!soft_body_enable_collision(world, sheet, 0.05, Bool_TRUE)._0) return 1;

struct Vec3 pos[64];
uint32_t n = soft_body_read_particles(world, sheet, pos, NULL, 64);
double low = 1.0e9;
for (uint32_t i = 0; i < n; i++)
    if (pos[i].y < low) low = pos[i].y;

// ⟦球顶为 0.6 + 0.5；薄片的中心线停在约一个代理|The sphere top is 0.6 + 0.5; the sheet's centreline stops about one proxy⟧
// ⟦半径之上。该偏移是半径，不是求解器穿透。|radius above it. That offset is the radius, not solver penetration.⟧
printf("lowest sheet particle y = %.3f, sphere top = %.3f\n", low, 1.1);
"##;

const SR_S4_C: &str = r##"// ⟦两个迭代计数，两类工作。|Two iteration counts, two jobs.⟧
// ⟦1) 软体自身的 XPBD 求解：其距离和体积约束。|1) The soft body's own XPBD solve: its distance and volume constraints.⟧
if (!soft_body_configure_solver(world, sheet, 1, 8, 1.0e-4)._0) return 1;

// ⟦2) 刚体接触求解器：代理球对盒子、地面和球体。|2) The rigid contact solver: proxy balls against boxes, floor and sphere.⟧
// ⟦该入口拒绝 0 以及大于 255 的值。|The entry rejects 0 and anything above 255.⟧
if (!world_set_integration_parameters(world, 1.0 / 60.0, 8, 0)._0) return 1;

// ⟦求解后额外的软体投影遍数，上限为 4。这不是更小的|Extra soft projection passes after the solve, capped at 4. This is not a⟧
// ⟦dt：帧仍然只积分一次。|smaller dt: the frame is still integrated once.⟧
if (soft_body_set_substeps(world, sheet, 2) == 0) return 1;

// ⟦这里没有接触刚度入口：软体 API 中的刚度值|Contact stiffness has no entry here: the stiffness values in the soft API⟧
// ⟦是自身/交叉碰撞和内聚的 XPBD 柔度，均为软体-软体。|are the XPBD compliance of self/cross collision and cohesion, all soft-soft.⟧
// ⟦对于代理到刚体的接触，选择质量比和代理半径，|For a proxy-to-rigid contact choose the mass ratio and the proxy radius,⟧
// ⟦然后让世界求解器迭代次数决定收敛的紧密程度。|then let the world solver iterations decide how tightly it converges.⟧
"##;

const SR_MAIN_C: &str = r##"// ⟦soft_rigid.c -- 完整场景；用生成的头文件编译。|soft_rigid.c -- the complete scene; compile with the generated header.⟧
#include "rigid_body.h"
#include <stdint.h>
#include <stdio.h>

static RigidBodyHandleRaw add_box(struct WorldHandle *world, double y, double mass) {
    struct RigidBodyBuilderHandle *rb = rigid_body_builder_create(BodyStatus_Dynamic);
    rigid_body_builder_set_translation(rb, (struct Vec3){0.0, y, 0.0});
    rigid_body_builder_set_additional_mass(rb, mass);
    RigidBodyHandleRaw body = world_insert_rigid_body(world, rigid_body_builder_build(rb));

    // ⟦碰撞体相对于刚体局部：中心 0，半边长 0.4 x 0.2 x 0.4。|The collider is local to the body: centre 0, half extents 0.4 x 0.2 x 0.4.⟧
    struct Obb shape = { {0.0, 0.0, 0.0}, {0.4, 0.2, 0.4}, {0.0, 0.0, 0.0, 1.0} };
    struct ColliderBuilderHandle *cb = collider_builder_create_obb(shape);
    collider_builder_set_friction(cb, 0.8);
    world_insert_collider_with_parent(world, collider_builder_build(cb), body);
    return body;
}

static uint32_t add_ball(struct WorldHandle *world) {
    // ⟦一个七粒子的八面体：中心、六个轴点、八个四面体。|A seven-particle octahedron: centre, six axis points, eight tetrahedra.⟧
    struct Vec3 p[7] = {
        {0.0, 2.2, 0.0}, {0.35, 2.2, 0.0}, {-0.35, 2.2, 0.0},
        {0.0, 2.55, 0.0}, {0.0, 1.85, 0.0}, {0.0, 2.2, 0.35}, {0.0, 2.2, -0.35}
    };
    uint32_t t[8][4] = {
        {0, 1, 3, 5}, {0, 3, 2, 5}, {0, 2, 4, 5}, {0, 4, 1, 5},
        {0, 1, 3, 6}, {0, 3, 2, 6}, {0, 2, 4, 6}, {0, 4, 1, 6}
    };
    uint32_t id = soft_body_build_tetra_mesh(world, (struct Vec3){0.0, -9.81, 0.0},
                                             p, 7, &t[0][0], 8, 0.02, 1.0e-4, 8);
    if (id == UINT32_MAX) {
        fprintf(stderr, "ball: %u\n", last_error_code());
        return id;
    }
    if (!soft_body_set_damping(world, id, 0.02)._0) return UINT32_MAX;
    return id;
}

static uint32_t add_sheet(struct WorldHandle *world) {
    uint32_t id = soft_body_create(world, (struct Vec3){0.0, -9.81, 0.0});
    if (id == UINT32_MAX) return id;
    if (!soft_body_configure_solver(world, id, 1, 8, 1.0e-4)._0) return UINT32_MAX;

    const int N = 8;
    const double spacing = 0.18, y0 = 1.5;
    const double x0 = 1.6 - 3.5 * spacing, z0 = -3.5 * spacing;
    for (int row = 0; row < N; row++)
        for (int col = 0; col < N; col++) {
            // ⟦把四个角钉在球体上方，让薄片垂挂。|Pin the four corners above the sphere so the sheet drapes.⟧
            int pinned = (row == 0 || row == N - 1) && (col == 0 || col == N - 1);
            struct Bool pin_flag;
            pin_flag._0 = pinned ? 1 : 0;
            if (soft_body_add_particle(world, id, x0 + col * spacing, y0,
                                       z0 + row * spacing, 0.01, pin_flag) == UINT32_MAX)
                return UINT32_MAX;
        }

    for (int row = 0; row < N; row++)
        for (int col = 0; col < N; col++) {
            int i = row * N + col;
            if (col + 1 < N && !soft_body_add_distance_constraint(world, id, i, i + 1, 0.0)._0)
                return UINT32_MAX;
            if (row + 1 < N && !soft_body_add_distance_constraint(world, id, i, i + N, 0.0)._0)
                return UINT32_MAX;
            if (row + 1 < N && col + 1 < N && !soft_body_add_bending(world, id, i, i + N + 1)._0)
                return UINT32_MAX;
        }
    if (!soft_body_set_damping(world, id, 0.02)._0) return UINT32_MAX;
    return id;
}

int main(void) {
    struct WorldHandle *world = world_create((struct Vec3){0.0, -9.81, 0.0});
    if (!world) return 1;
    if (!world_set_integration_parameters(world, 1.0 / 60.0, 8, 0)._0) return 1;

    // ⟦地面：一个法线朝上的固定半空间。|Floor: a fixed half-space with its normal up.⟧
    world_insert_collider(world,
        collider_builder_build(collider_builder_create_halfspace((struct Vec3){0.0, 1.0, 0.0})));

    add_box(world, 0.2, 0.5);
    add_box(world, 0.6, 0.5);
    RigidBodyHandleRaw upper = add_box(world, 1.0, 0.5);

    // ⟦固定球体，然后是堆叠上方的软球，再上方是薄片。|Fixed sphere, then the soft ball above the stack and the sheet above it.⟧
    struct Sphere sphere = { {1.6, 0.6, 0.0}, 0.5 };
    world_insert_collider(world,
        collider_builder_build(collider_builder_create_sphere(sphere)));

    uint32_t ball = add_ball(world);
    uint32_t sheet = add_sheet(world);
    if (ball == UINT32_MAX || sheet == UINT32_MAX) {
        fprintf(stderr, "soft body build failed: %u\n", last_error_code());
        world_destroy(world);
        return 1;
    }

    // ⟦在所有粒子存在后启用碰撞；之后添加粒子|Enable collision after every particle exists; adding particles later does⟧
    // ⟦不会重建代理。|not rebuild the proxies.⟧
    if (!soft_body_enable_collision(world, ball, 0.06, Bool_TRUE)._0 ||
        !soft_body_enable_collision(world, sheet, 0.05, Bool_TRUE)._0) {
        fprintf(stderr, "enable collision: %u\n", last_error_code());
        world_destroy(world);
        return 1;
    }

    for (int frame = 0; frame < 300; frame++) {
        world_step(world, 1.0 / 60.0);
        if (last_error_code() != 0) {
            fprintf(stderr, "step %d: %u\n", frame, last_error_code());
            break;
        }
    }

    struct Vec3 top;
    rigid_body_get_translation_out(world, upper, &top);

    double fx[7] = {0}, fy[7] = {0}, fz[7] = {0};
    uint32_t contacts = soft_body_read_contact_force(world, ball, fx, fy, fz, 7);

    struct Vec3 sheet_pos[64];
    uint32_t n = soft_body_read_particles(world, sheet, sheet_pos, NULL, 64);
    double low = 1.0e9;
    for (uint32_t i = 0; i < n; i++)
        if (sheet_pos[i].y < low) low = sheet_pos[i].y;

    printf("top box y = %.3f m\n", top.y);
    printf("ball contact particles = %u, fy sum = %.3f\n",
           contacts, fy[0] + fy[1] + fy[2] + fy[3] + fy[4] + fy[5] + fy[6]);
    printf("lowest sheet particle y = %.3f m (sphere top 1.100 m)\n", low);

    world_destroy(world);
    return 0;
}
"##;

const SR_MAIN_JNI: &str = r##"// ⟦SoftRigid.java -- 通过已发布的 MPSNative 方法的同一场景。|SoftRigid.java -- the same scene through the published MPSNative methods.⟧
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class SoftRigid {
    private static final int DYNAMIC = 0;      // ⟦BodyStatus_Dynamic|BodyStatus_Dynamic⟧

    public static void main(String[] args) {
        System.load(args[0]);
        long world = worldCreate(0, -9.81, 0);
        try (Arena arena = Arena.ofConfined()) {
            if (!worldSetIntegrationParameters(world, 1.0 / 60.0, 8, 0))
                fail("integration");

            // ⟦地面：无父体的固定半空间。|Floor: a parentless fixed half-space.⟧
            worldInsertCollider(world,
                    colliderBuilderBuild(colliderBuilderCreateHalfSpace(0, 1, 0)));

            box(world, 0.2, 0.5);
            box(world, 0.6, 0.5);
            long upper = box(world, 1.0, 0.5);

            // ⟦固定球体，然后是软球和薄片。|Fixed sphere, then the soft ball and the sheet.⟧
            worldInsertCollider(world,
                    colliderBuilderBuild(colliderBuilderCreateSphere(1.6, 0.6, 0, 0.5)));

            long ball = ball(world, arena);
            long sheet = sheet(world);

            // ⟦在所有粒子存在后启用：之后添加粒子|Enable after every particle exists: adding particles later does⟧
            // ⟦不会重建代理。|not rebuild the proxies.⟧
            if (!softBodyEnableCollision(world, (int) ball, 0.06, 1))
                fail("ball collision");
            if (!softBodyEnableCollision(world, (int) sheet, 0.05, 1))
                fail("sheet collision");

            for (int frame = 0; frame < 300; frame++) {
                worldStep(world, 1.0 / 60.0);
                if (abiLastErrorCode() != 0) fail("step " + frame);
            }

            MemorySegment top = arena.allocate(24);       // ⟦Vec3|Vec3⟧
            rigidBodyGetTranslationOut(world, upper, top.address());

            int n = softBodyReadParticles(world, (int) ball, 0L, 0L, 0);
            MemorySegment fx = arena.allocate(8L * n, 8);
            MemorySegment fy = arena.allocate(8L * n, 8);
            MemorySegment fz = arena.allocate(8L * n, 8);
            int contacts = softBodyReadContactForce(world, (int) ball,
                    fx.address(), fy.address(), fz.address(), n);

            int sn = softBodyReadParticles(world, (int) sheet, 0L, 0L, 0);
            MemorySegment sp = arena.allocate(24L * sn, 8);
            softBodyReadParticles(world, (int) sheet, sp.address(), 0L, sn);
            double low = 1.0e9;
            for (int i = 0; i < sn; i++) {
                double y = sp.get(ValueLayout.JAVA_DOUBLE, 24L * i + 8);
                if (y < low) low = y;
            }

            double fySum = 0;
            for (int i = 0; i < contacts; i++)
                fySum += fy.get(ValueLayout.JAVA_DOUBLE, 8L * i);

            System.out.printf("top box y = %.3f m%n", top.get(ValueLayout.JAVA_DOUBLE, 8));
            System.out.printf("ball contact particles = %d, fy sum = %.3f%n", contacts, fySum);
            System.out.printf("lowest sheet particle y = %.3f m (sphere top 1.100 m)%n", low);
        } finally {
            worldDestroy(world);
        }
    }

    private static long box(long world, double y, double mass) {
        long builder = rigidBodyBuilderCreate(DYNAMIC);
        rigidBodyBuilderSetTranslation(builder, 0, y, 0);
        rigidBodyBuilderSetAdditionalMass(builder, mass);
        long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));

        long cb = colliderBuilderCreateObb(0, 0, 0, 0.4, 0.2, 0.4, 0, 0, 0, 1);
        colliderBuilderSetFriction(cb, 0.8);
        worldInsertColliderWithParent(world, colliderBuilderBuild(cb), body);
        return body;
    }

    private static long ball(long world, Arena arena) {
        // ⟦中心加六个轴点，然后闭合中心的八个面。|Centre plus six axis points, then the eight faces closed on the centre.⟧
        final double[][] p = {
                {0, 2.2, 0}, {0.35, 2.2, 0}, {-0.35, 2.2, 0},
                {0, 2.55, 0}, {0, 1.85, 0}, {0, 2.2, 0.35}, {0, 2.2, -0.35}
        };
        final int[][] tets = {
                {0, 1, 3, 5}, {0, 3, 2, 5}, {0, 2, 4, 5}, {0, 4, 1, 5},
                {0, 1, 3, 6}, {0, 3, 2, 6}, {0, 2, 4, 6}, {0, 4, 1, 6}
        };

        MemorySegment pos = arena.allocate(24L * p.length, 8);
        for (int i = 0; i < p.length; i++) {
            pos.set(ValueLayout.JAVA_DOUBLE, 24L * i, p[i][0]);
            pos.set(ValueLayout.JAVA_DOUBLE, 24L * i + 8, p[i][1]);
            pos.set(ValueLayout.JAVA_DOUBLE, 24L * i + 16, p[i][2]);
        }

        MemorySegment t = arena.allocate(16L * tets.length, 4);
        int k = 0;
        for (int[] tet : tets)
            for (int i : tet)
                t.set(ValueLayout.JAVA_INT, 4L * k++, i);

        long id = softBodyBuildTetraMesh(world, 0, -9.81, 0,
                pos.address(), p.length, t.address(), tets.length, 0.02, 1.0e-4, 8);
        if (id < 0) fail("ball");
        if (!softBodySetDamping(world, (int) id, 0.02)) fail("ball damping");
        return id;
    }

    private static long sheet(long world) {
        long created = softBodyCreate(world, 0, -9.81, 0);
        if (created < 0) fail("sheet");
        int id = (int) created;
        if (!softBodyConfigureSolver(world, id, 1, 8, 1.0e-4)) fail("sheet solver");

        final int N = 8;
        final double spacing = 0.18, y0 = 1.5;
        final double x0 = 1.6 - 3.5 * spacing, z0 = -3.5 * spacing;
        for (int row = 0; row < N; row++)
            for (int col = 0; col < N; col++) {
                boolean pinned = (row == 0 || row == N - 1) && (col == 0 || col == N - 1);
                long particle = softBodyAddParticle(world, id,
                        x0 + col * spacing, y0, z0 + row * spacing, 0.01, pinned ? 1 : 0);
                if (particle < 0) fail("sheet particle");
            }

        for (int row = 0; row < N; row++)
            for (int col = 0; col < N; col++) {
                int i = row * N + col;
                if (col + 1 < N && !softBodyAddDistanceConstraint(world, id, i, i + 1, 0.0))
                    fail("sheet right edge");
                if (row + 1 < N && !softBodyAddDistanceConstraint(world, id, i, i + N, 0.0))
                    fail("sheet down edge");
                if (row + 1 < N && col + 1 < N && !softBodyAddBending(world, id, i, i + N + 1))
                    fail("sheet bend");
            }

        if (!softBodySetDamping(world, id, 0.02)) fail("sheet damping");
        return created;
    }

    private static void fail(String what) {
        throw new IllegalStateException(what + ": " + abiLastErrorCode());
    }
}
"##;

const SR_MAIN_FFM: &str = r##"// ⟦SoftRigidFfm.java -- 通过 java.lang.foreign 在 C ABI 上的同一场景。|SoftRigidFfm.java -- the same scene over the C ABI with java.lang.foreign.⟧
import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.MemoryLayout;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.SymbolLookup;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

public final class SoftRigidFfm {
    private static final Linker LINKER = Linker.nativeLinker();

    // ⟦C 布局：Vec3 = 3 个 double；Obb = 中心 + 半边长 + 四元数。|C layouts: Vec3 = 3 doubles; Obb = centre + half extents + quaternion.⟧
    private static final MemoryLayout VEC3 = MemoryLayout.structLayout(
            JAVA_DOUBLE.withName("x"), JAVA_DOUBLE.withName("y"), JAVA_DOUBLE.withName("z"));
    private static final MemoryLayout QUAT = MemoryLayout.structLayout(
            JAVA_DOUBLE.withName("i"), JAVA_DOUBLE.withName("j"),
            JAVA_DOUBLE.withName("k"), JAVA_DOUBLE.withName("w"));
    private static final MemoryLayout OBB = MemoryLayout.structLayout(
            VEC3.withName("center"), VEC3.withName("half_extents"), QUAT.withName("rotation"));
    private static final MemoryLayout SPHERE = MemoryLayout.structLayout(
            VEC3.withName("center"), JAVA_DOUBLE.withName("radius"));

    private static MethodHandle fn(SymbolLookup lookup, String name, FunctionDescriptor d) {
        return LINKER.downcallHandle(lookup.find(name).orElseThrow(), d);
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
            SymbolLookup lookup = SymbolLookup.libraryLookup(Path.of(args[0]), arena);

            // ⟦FFM 宿主在调用前先探测接口。|An FFM host probes the surface before calling it.⟧
            MethodHandle supports = fn(lookup, "abi_supports_ffm", FunctionDescriptor.of(JAVA_BYTE));
            if ((byte) supports.invokeExact() != 1)
                throw new IllegalStateException("abi_supports_ffm returned 0");

            MethodHandle worldCreate = fn(lookup, "world_create", FunctionDescriptor.of(ADDRESS, VEC3));
            MethodHandle worldDestroy = fn(lookup, "world_destroy", FunctionDescriptor.ofVoid(ADDRESS));
            MethodHandle worldStep = fn(lookup, "world_step", FunctionDescriptor.ofVoid(ADDRESS, JAVA_DOUBLE));
            MethodHandle setParams = fn(lookup, "world_set_integration_parameters",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_DOUBLE, JAVA_INT, JAVA_INT));

            MethodHandle bodyBuilder = fn(lookup, "rigid_body_builder_create",
                    FunctionDescriptor.of(ADDRESS, JAVA_INT));
            MethodHandle bodyPose = fn(lookup, "rigid_body_builder_set_translation",
                    FunctionDescriptor.ofVoid(ADDRESS, VEC3));
            MethodHandle bodyMass = fn(lookup, "rigid_body_builder_set_additional_mass",
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_DOUBLE));
            MethodHandle bodyBuild = fn(lookup, "rigid_body_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle insertBody = fn(lookup, "world_insert_rigid_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));

            MethodHandle obbBuilder = fn(lookup, "collider_builder_create_obb",
                    FunctionDescriptor.of(ADDRESS, OBB));
            MethodHandle sphereBuilder = fn(lookup, "collider_builder_create_sphere",
                    FunctionDescriptor.of(ADDRESS, SPHERE));
            MethodHandle halfspaceBuilder = fn(lookup, "collider_builder_create_halfspace",
                    FunctionDescriptor.of(ADDRESS, VEC3));
            MethodHandle colliderBuild = fn(lookup, "collider_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle colliderFriction = fn(lookup, "collider_builder_set_friction",
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_DOUBLE));
            MethodHandle insertCollider = fn(lookup, "world_insert_collider",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle insertChild = fn(lookup, "world_insert_collider_with_parent",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS, JAVA_LONG));

            MethodHandle softCreate = fn(lookup, "soft_body_create",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, VEC3));
            MethodHandle softSolver = fn(lookup, "soft_body_configure_solver",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT, JAVA_INT, JAVA_INT, JAVA_DOUBLE));
            MethodHandle softParticle = fn(lookup, "soft_body_add_particle",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_BYTE));
            MethodHandle softEdge = fn(lookup, "soft_body_add_distance_constraint",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT, JAVA_INT, JAVA_INT, JAVA_DOUBLE));
            MethodHandle softBend = fn(lookup, "soft_body_add_bending",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT, JAVA_INT, JAVA_INT));
            MethodHandle softBuild = fn(lookup, "soft_body_build_tetra_mesh",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, VEC3, ADDRESS, JAVA_INT, ADDRESS,
                            JAVA_INT, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_INT));
            MethodHandle softCollision = fn(lookup, "soft_body_enable_collision",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT, JAVA_DOUBLE, JAVA_BYTE));
            MethodHandle softDamping = fn(lookup, "soft_body_set_damping",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT, JAVA_DOUBLE));
            MethodHandle readParticles = fn(lookup, "soft_body_read_particles",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, ADDRESS, ADDRESS, JAVA_INT));
            MethodHandle readContact = fn(lookup, "soft_body_read_contact_force",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, ADDRESS, ADDRESS, ADDRESS, JAVA_INT));
            MethodHandle readBody = fn(lookup, "rigid_body_get_translation_out",
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_LONG, ADDRESS));
            MethodHandle lastError = fn(lookup, "last_error_code", FunctionDescriptor.of(JAVA_INT));

            MemorySegment world = (MemorySegment) worldCreate.invokeExact(vec(arena, 0, -9.81, 0));
            if (world.address() == 0) throw new IllegalStateException("world_create returned null");
            if ((byte) setParams.invokeExact(world, 1.0 / 60.0, 8, 0) != 1)
                throw new IllegalStateException("integration parameters");

            // ⟦地面：法线朝上的无父体半空间。|Floor: a parentless half-space with its normal up.⟧
            MemorySegment floor = (MemorySegment) colliderBuild.invokeExact(
                    (MemorySegment) halfspaceBuilder.invokeExact(vec(arena, 0, 1, 0)));
            insertCollider.invokeExact(world, floor);

            // ⟦三个动态盒子；每个 OBB 相对于其刚体局部。|Three dynamic boxes; each OBB is local to its body.⟧
            MemorySegment obb = arena.allocate(OBB);
            long upper = 0;
            for (int i = 0; i < 3; i++) {
                MemorySegment builder = (MemorySegment) bodyBuilder.invokeExact(0);   // ⟦dynamic|dynamic⟧
                bodyPose.invokeExact(builder, vec(arena, 0.0, 0.2 + i * 0.4, 0.0));
                bodyMass.invokeExact(builder, 0.5);
                long body = (long) insertBody.invokeExact(world,
                        (MemorySegment) bodyBuild.invokeExact(builder));

                obb.set(JAVA_DOUBLE, 0, 0.0);  obb.set(JAVA_DOUBLE, 8, 0.0);
                obb.set(JAVA_DOUBLE, 16, 0.0); obb.set(JAVA_DOUBLE, 24, 0.4);
                obb.set(JAVA_DOUBLE, 32, 0.2); obb.set(JAVA_DOUBLE, 40, 0.4);
                obb.set(JAVA_DOUBLE, 48, 0.0); obb.set(JAVA_DOUBLE, 56, 0.0);
                obb.set(JAVA_DOUBLE, 64, 0.0); obb.set(JAVA_DOUBLE, 72, 1.0);

                MemorySegment cb = (MemorySegment) obbBuilder.invokeExact(obb);
                colliderFriction.invokeExact(cb, 0.8);
                long collider = (long) insertChild.invokeExact(world,
                        (MemorySegment) colliderBuild.invokeExact(cb), body);
                if (i == 2) upper = body;
            }

            // ⟦固定球体。|Fixed sphere.⟧
            MemorySegment sphere = arena.allocate(SPHERE);
            sphere.set(JAVA_DOUBLE, 0, 1.6);  sphere.set(JAVA_DOUBLE, 8, 0.6);
            sphere.set(JAVA_DOUBLE, 16, 0.0); sphere.set(JAVA_DOUBLE, 24, 0.5);
            long sphereCollider = (long) insertCollider.invokeExact(world,
                    (MemorySegment) colliderBuild.invokeExact(
                            (MemorySegment) sphereBuilder.invokeExact(sphere)));

            // ⟦软球：七个粒子、八个四面体，每个粒子一个 0.02 kg 的代理。|Soft ball: seven particles, eight tetrahedra, one 0.02 kg proxy each.⟧
            final int np = 7;
            final double[][] p = {
                    {0, 2.2, 0}, {0.35, 2.2, 0}, {-0.35, 2.2, 0},
                    {0, 2.55, 0}, {0, 1.85, 0}, {0, 2.2, 0.35}, {0, 2.2, -0.35}
            };
            final int[][] tets = {
                    {0, 1, 3, 5}, {0, 3, 2, 5}, {0, 2, 4, 5}, {0, 4, 1, 5},
                    {0, 1, 3, 6}, {0, 3, 2, 6}, {0, 2, 4, 6}, {0, 4, 1, 6}
            };
            MemorySegment ballPos = arena.allocate(24L * np, 8);
            for (int i = 0; i < np; i++) {
                ballPos.set(JAVA_DOUBLE, 24L * i, p[i][0]);
                ballPos.set(JAVA_DOUBLE, 24L * i + 8, p[i][1]);
                ballPos.set(JAVA_DOUBLE, 24L * i + 16, p[i][2]);
            }
            MemorySegment tetSeg = arena.allocate(16L * tets.length, 4);
            int k = 0;
            for (int[] tet : tets)
                for (int i : tet)
                    tetSeg.set(JAVA_INT, 4L * k++, i);

            int ball = (int) softBuild.invokeExact(world, vec(arena, 0, -9.81, 0),
                    ballPos, np, tetSeg, tets.length, 0.02, 1.0e-4, 8);
            if (ball < 0) throw new IllegalStateException("ball build");
            if ((byte) softDamping.invokeExact(world, ball, 0.02) != 1)
                throw new IllegalStateException("ball damping");

            // ⟦薄片：8 x 8 的距离约束网格，四个角被钉住。|Sheet: an 8 x 8 distance-constraint grid with four pinned corners.⟧
            int sheet = (int) softCreate.invokeExact(world, vec(arena, 0, -9.81, 0));
            if (sheet < 0) throw new IllegalStateException("sheet create");
            if ((byte) softSolver.invokeExact(world, sheet, 1, 8, 1.0e-4) != 1)
                throw new IllegalStateException("sheet solver");

            final int n = 8;
            final double spacing = 0.18, y0 = 1.5;
            final double x0 = 1.6 - 3.5 * spacing, z0 = -3.5 * spacing;
            for (int row = 0; row < n; row++)
                for (int col = 0; col < n; col++) {
                    int pinned = (row == 0 || row == n - 1) && (col == 0 || col == n - 1) ? 1 : 0;
                    int particle = (int) softParticle.invokeExact(world, sheet,
                            x0 + col * spacing, y0, z0 + row * spacing, 0.01, (byte) pinned);
                    if (particle < 0) throw new IllegalStateException("sheet particle");
                }

            for (int row = 0; row < n; row++)
                for (int col = 0; col < n; col++) {
                    int i = row * n + col;
                    if (col + 1 < n) softEdge.invokeExact(world, sheet, i, i + 1, 0.0);
                    if (row + 1 < n) softEdge.invokeExact(world, sheet, i, i + n, 0.0);
                    if (row + 1 < n && col + 1 < n) softBend.invokeExact(world, sheet, i, i + n + 1);
                }
            if ((byte) softDamping.invokeExact(world, sheet, 0.02) != 1)
                throw new IllegalStateException("sheet damping");

            // ⟦在所有粒子存在后启用。|Enable after every particle exists.⟧
            if ((byte) softCollision.invokeExact(world, ball, 0.06, (byte) 1) != 1)
                throw new IllegalStateException("ball collision");
            if ((byte) softCollision.invokeExact(world, sheet, 0.05, (byte) 1) != 1)
                throw new IllegalStateException("sheet collision");

            for (int frame = 0; frame < 300; frame++) {
                worldStep.invokeExact(world, 1.0 / 60.0);
                if ((int) lastError.invokeExact() != 0)
                    throw new IllegalStateException("step " + frame);
            }

            MemorySegment top = arena.allocate(VEC3);
            readBody.invokeExact(world, upper, top);

            int count = (int) readParticles.invokeExact(world, ball,
                    MemorySegment.NULL, MemorySegment.NULL, 0);
            MemorySegment fx = arena.allocate(8L * count, 8);
            MemorySegment fy = arena.allocate(8L * count, 8);
            MemorySegment fz = arena.allocate(8L * count, 8);
            int contacts = (int) readContact.invokeExact(world, ball, fx, fy, fz, count);

            int sn = (int) readParticles.invokeExact(world, sheet,
                    MemorySegment.NULL, MemorySegment.NULL, 0);
            MemorySegment sp = arena.allocate(24L * sn, 8);
            readParticles.invokeExact(world, sheet, sp, MemorySegment.NULL, sn);
            double low = 1.0e9;
            for (int i = 0; i < sn; i++) {
                double y = sp.get(JAVA_DOUBLE, 24L * i + 8);
                if (y < low) low = y;
            }
            double fySum = 0;
            for (int i = 0; i < contacts; i++) fySum += fy.get(JAVA_DOUBLE, 8L * i);

            System.out.printf("top box y = %.3f m%n", top.get(JAVA_DOUBLE, 8));
            System.out.printf("ball contact particles = %d, fy sum = %.3f%n", contacts, fySum);
            System.out.printf("lowest sheet particle y = %.3f m (sphere top 1.100 m)%n", low);

            worldDestroy.invokeExact(world);
        }
    }
}
"##;

const SR_MAIN_RUST: &str = r##"// ⟦soft_rigid.rs - 三个刚体盒子、一个软球和一张垂挂的薄片位于|soft_rigid.rs - three rigid boxes, a soft ball and a draped sheet on one⟧
// ⟦一个地面上，通过 C ABI。构建：rustc soft_rigid.rs -L target/release|floor, through the C ABI.  Build: rustc soft_rigid.rs -L target/release⟧
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Vec3 { x: f64, y: f64, z: f64 }

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Quat { i: f64, j: f64, k: f64, w: f64 }

// ⟦struct Bool 是一字节：非零字段为 true。|struct Bool is one byte: a non-zero field is true.⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct Bool { _0: u8 }

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Sphere { center: Vec3, radius: f64 }

// ⟦Obb 携带局部的中心、半边长和旋转。|Obb carries a local centre, half extents and a rotation.⟧
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Obb { center: Vec3, half_extents: Vec3, rotation: Quat }

// ⟦句柄保持不透明：只有指针值跨过此边界。|Handles stay opaque: only the pointer value crosses this boundary.⟧
#[repr(C)]
struct WorldHandle { _private: [u8; 0] }
#[repr(C)]
struct RigidBodyBuilderHandle { _private: [u8; 0] }
#[repr(C)]
struct RigidBodyMemHandle { _private: [u8; 0] }
#[repr(C)]
struct ColliderBuilderHandle { _private: [u8; 0] }
#[repr(C)]
struct ColliderMemHandle { _private: [u8; 0] }

#[link(name = "mps")]
unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn world_step(world: *mut WorldHandle, delta_seconds: f64);
    fn world_set_integration_parameters(world: *mut WorldHandle, dt: f64,
                                        solver_iterations: u32, ccd_substeps: u32) -> Bool;
    fn world_insert_collider(world: *mut WorldHandle,
                             memory_handle: *mut ColliderMemHandle) -> u64;
    fn world_insert_collider_with_parent(world: *mut WorldHandle,
                                         memory_handle: *mut ColliderMemHandle,
                                         parent: u64) -> u64;
    fn rigid_body_builder_create(status: u32) -> *mut RigidBodyBuilderHandle;
    fn rigid_body_builder_build(builder: *mut RigidBodyBuilderHandle) -> *mut RigidBodyMemHandle;
    fn rigid_body_builder_set_translation(builder: *mut RigidBodyBuilderHandle,
                                          translation: Vec3);
    fn rigid_body_builder_set_additional_mass(builder: *mut RigidBodyBuilderHandle, mass: f64);
    fn world_insert_rigid_body(world: *mut WorldHandle,
                               memory_handle: *mut RigidBodyMemHandle) -> u64;
    fn rigid_body_get_translation_out(world: *const WorldHandle, handle: u64,
                                      out_translation: *mut Vec3);
    fn collider_builder_create(shape_type: u32, shape_data: Vec3) -> *mut ColliderBuilderHandle;
    fn collider_builder_create_obb(obb: Obb) -> *mut ColliderBuilderHandle;
    fn collider_builder_create_sphere(sphere: Sphere) -> *mut ColliderBuilderHandle;
    fn collider_builder_create_halfspace(normal: Vec3) -> *mut ColliderBuilderHandle;
    fn collider_builder_build(builder: *mut ColliderBuilderHandle) -> *mut ColliderMemHandle;
    fn collider_builder_set_friction(builder: *mut ColliderBuilderHandle, friction: f64);
    fn soft_body_create(world: *mut WorldHandle, gravity: Vec3) -> u32;
    fn soft_body_configure_solver(world: *mut WorldHandle, id: u32, solver_mode: u32,
                                  iterations: u32, compliance: f64) -> Bool;
    fn soft_body_set_damping(world: *mut WorldHandle, id: u32, d: f64) -> Bool;
    fn soft_body_add_particle(world: *mut WorldHandle, id: u32, x: f64, y: f64, z: f64,
                              mass: f64, pinned: Bool) -> u32;
    fn soft_body_add_distance_constraint(world: *mut WorldHandle, id: u32, a: u32, b: u32,
                                         compliance: f64) -> Bool;
    fn soft_body_add_bending(world: *mut WorldHandle, id: u32, p: u32, q: u32) -> Bool;
    fn soft_body_build_tetra_mesh(world: *mut WorldHandle, gravity: Vec3,
                                  particles: *const Vec3, particles_len: u32,
                                  tets: *const u32, tets_len: u32, particle_mass: f64,
                                  compliance: f64, iterations: u32) -> u32;
    fn soft_body_enable_collision(world: *mut WorldHandle, id: u32,
                                  particle_radius: f64, enabled: Bool) -> Bool;
    fn soft_body_read_particles(world: *const WorldHandle, id: u32, out_pos: *mut Vec3,
                                out_inv_mass: *mut f64, capacity: u32) -> u32;
    fn soft_body_read_contact_force(world: *const WorldHandle, id: u32, out_fx: *mut f64,
                                    out_fy: *mut f64, out_fz: *mut f64,
                                    capacity: u32) -> u32;
    fn last_error_code() -> u32;
}

const TRUE: Bool = Bool { _0: 1 };

fn v3(x: f64, y: f64, z: f64) -> Vec3 { Vec3 { x, y, z } }

// ⟦box 是一个动态刚体加一个局部 OBB 碰撞体。|box is a dynamic body plus a local OBB collider.⟧
unsafe fn add_box(world: *mut WorldHandle, y: f64, mass: f64) -> u64 {
    // ⟦SAFETY：world 在整个场景期间存活。|SAFETY: world is live for the whole scene.⟧
    unsafe {
        let rb = rigid_body_builder_create(0);              // ⟦BodyStatus_Dynamic|BodyStatus_Dynamic⟧
        rigid_body_builder_set_translation(rb, v3(0.0, y, 0.0));
        rigid_body_builder_set_additional_mass(rb, mass);
        let body = world_insert_rigid_body(world, rigid_body_builder_build(rb));

        // ⟦碰撞体相对于刚体局部：中心 0，半边长 0.4 x 0.2 x 0.4。|The collider is local to the body: centre 0, half extents 0.4 x 0.2 x 0.4.⟧
        let shape = Obb { center: v3(0.0, 0.0, 0.0), half_extents: v3(0.4, 0.2, 0.4),
                          rotation: Quat { i: 0.0, j: 0.0, k: 0.0, w: 1.0 } };
        let cb = collider_builder_create_obb(shape);
        collider_builder_set_friction(cb, 0.8);
        world_insert_collider_with_parent(world, collider_builder_build(cb), body);
        body
    }
}

// ⟦一个七粒子的八面体：中心、六个轴点、八个四面体。|A seven-particle octahedron: centre, six axis points, eight tetrahedra.⟧
unsafe fn add_ball(world: *mut WorldHandle) -> u32 {
    // ⟦SAFETY：world 在整个场景期间存活。|SAFETY: world is live for the whole scene.⟧
    unsafe {
        let p = [
            v3(0.0, 2.2, 0.0), v3(0.35, 2.2, 0.0), v3(-0.35, 2.2, 0.0),
            v3(0.0, 2.55, 0.0), v3(0.0, 1.85, 0.0), v3(0.0, 2.2, 0.35),
            v3(0.0, 2.2, -0.35),
        ];
        let tets: [u32; 32] = [
            0, 1, 3, 5, 0, 3, 2, 5, 0, 2, 4, 5, 0, 4, 1, 5,
            0, 1, 3, 6, 0, 3, 2, 6, 0, 2, 4, 6, 0, 4, 1, 6,
        ];
        let id = soft_body_build_tetra_mesh(world, v3(0.0, -9.81, 0.0),
                                            p.as_ptr(), 7, tets.as_ptr(), 8,
                                            0.02, 1.0e-4, 8);
        if id == u32::MAX { return id; }
        if soft_body_set_damping(world, id, 0.02)._0 == 0 { return u32::MAX; }
        id
    }
}

// ⟦一个 8 x 8 的距离约束薄片，四个角被钉住。|An 8 x 8 sheet of distance constraints with the four corners pinned.⟧
unsafe fn add_sheet(world: *mut WorldHandle) -> u32 {
    // ⟦SAFETY：world 在整个场景期间存活。|SAFETY: world is live for the whole scene.⟧
    unsafe {
        let id = soft_body_create(world, v3(0.0, -9.81, 0.0));
        if id == u32::MAX { return id; }
        if soft_body_configure_solver(world, id, 1, 8, 1.0e-4)._0 == 0 { return u32::MAX; }

        let n = 8usize;
        let (spacing, y0) = (0.18, 1.5);
        let (x0, z0) = (1.6 - 3.5 * spacing, -3.5 * spacing);
        for row in 0..n {
            for col in 0..n {
                // ⟦把四个角钉在球体上方，让薄片垂挂。|Pin the four corners above the sphere so the sheet drapes.⟧
                let pinned = (row == 0 || row == n - 1) && (col == 0 || col == n - 1);
                let pin = Bool { _0: if pinned { 1 } else { 0 } };
                let added = soft_body_add_particle(
                    world, id, x0 + col as f64 * spacing, y0,
                    z0 + row as f64 * spacing, 0.01, pin);
                if added == u32::MAX { return u32::MAX; }
            }
        }

        for row in 0..n {
            for col in 0..n {
                let i = (row * n + col) as u32;
                if col + 1 < n
                    && soft_body_add_distance_constraint(world, id, i, i + 1, 0.0)._0 == 0 {
                    return u32::MAX;
                }
                if row + 1 < n
                    && soft_body_add_distance_constraint(world, id, i, i + n as u32, 0.0)._0 == 0 {
                    return u32::MAX;
                }
                if row + 1 < n && col + 1 < n
                    && soft_body_add_bending(world, id, i, i + n as u32 + 1)._0 == 0 {
                    return u32::MAX;
                }
            }
        }
        if soft_body_set_damping(world, id, 0.02)._0 == 0 { return u32::MAX; }
        id
    }
}

fn main() {
    // ⟦SAFETY：world 动态库在进程生命周期内一直加载，且下面每个|SAFETY: the world cdylib is loaded for the process lifetime, and every⟧
    // ⟦句柄都来自本函数中对此世界的创建调用。|handle below comes from a create call on this world in this function.⟧
    unsafe {
        let world = world_create(v3(0.0, -9.81, 0.0));
        if world.is_null() { return; }
        if world_set_integration_parameters(world, 1.0 / 60.0, 8, 0)._0 == 0 {
            world_destroy(world);
            return;
        }

        // ⟦地面：一个法线朝上的固定半空间。|Floor: a fixed half-space with its normal up.⟧
        world_insert_collider(world,
            collider_builder_build(collider_builder_create_halfspace(v3(0.0, 1.0, 0.0))));

        add_box(world, 0.2, 0.5);
        add_box(world, 0.6, 0.5);
        let upper = add_box(world, 1.0, 0.5);

        // ⟦固定球体，然后是堆叠上方的软球，再上方是薄片。|Fixed sphere, then the soft ball above the stack and the sheet above it.⟧
        let sphere = Sphere { center: v3(1.6, 0.6, 0.0), radius: 0.5 };
        world_insert_collider(world,
            collider_builder_build(collider_builder_create_sphere(sphere)));

        let ball = add_ball(world);
        let sheet = add_sheet(world);
        if ball == u32::MAX || sheet == u32::MAX {
            println!("soft body build failed: {}", last_error_code());
            world_destroy(world);
            return;
        }

        // ⟦在所有粒子存在后启用碰撞；之后添加粒子|Enable collision after every particle exists; adding particles later⟧
        // ⟦不会重建代理。|does not rebuild the proxies.⟧
        if soft_body_enable_collision(world, ball, 0.06, TRUE)._0 == 0
            || soft_body_enable_collision(world, sheet, 0.05, TRUE)._0 == 0 {
            println!("enable collision: {}", last_error_code());
            world_destroy(world);
            return;
        }

        for frame in 0..300 {
            world_step(world, 1.0 / 60.0);
            if last_error_code() != 0 {
                println!("step {}: {}", frame, last_error_code());
                break;
            }
        }

        let mut top = Vec3::default();
        rigid_body_get_translation_out(world, upper, &mut top);

        let (mut fx, mut fy, mut fz) = ([0.0f64; 7], [0.0f64; 7], [0.0f64; 7]);
        let contacts = soft_body_read_contact_force(world, ball, fx.as_mut_ptr(),
                                                    fy.as_mut_ptr(), fz.as_mut_ptr(), 7);

        let mut sheet_pos = [Vec3::default(); 64];
        let n = soft_body_read_particles(world, sheet, sheet_pos.as_mut_ptr(),
                                         std::ptr::null_mut(), 64);
        let mut low = 1.0e9;
        for i in 0..n as usize {
            if sheet_pos[i].y < low { low = sheet_pos[i].y; }
        }

        println!("top box y = {:.3} m", top.y);
        println!("ball contact particles = {}, fy sum = {:.3}",
                 contacts, fy.iter().sum::<f64>());
        println!("lowest sheet particle y = {:.3} m (sphere top 1.100 m)", low);

        world_destroy(world);
    }
}"##;

/// Soft bodies against rigid bodies — proxy collision, mass ratio, stiffness.
///
/// Prose lives in `i18n/locales/*.ftl` (`sr-*`); the code lives in the
/// constants above so a snippet can never be mangled by the i18n pipeline.
/// Every C name is the generated header's and every JNI name is a published
/// `MPSNative` method.
pub fn SoftRigidTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-soft-rigid", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("sr-tag") } }
                h1 { class: "page-title", { t!("sr-title") } }
                p { class: "page-desc", { t!("sr-desc") } }
            }
            div { class: "page-index", "T·48" }
        }

        // ── Opening ─────────────────────────────────────────────────────
        div { class: "section-card",
            p { class: "p-lead", { t!("sr-intro") } }
        }

        // ── 1. The proxy bridge ─────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sr-s1-title") } }
            p { class: "p-lead", { t!("sr-s1-p1") } }
            p { class: "p-muted", { t!("sr-s1-p2") } }
            div { class: "code-block",
                pre { "data-lang": "c", code { { crate::code_loc::loc(SR_S1_C) } } }
            }
            p { class: "p-muted", { t!("sr-s1-p3") } }
        }

        // ── 2. The soft ball on the stack ───────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sr-s2-title") } }
            p { class: "p-lead", { t!("sr-s2-p1") } }
            p { class: "p-muted", { t!("sr-s2-p2") } }
            div { class: "code-block",
                pre { "data-lang": "c", code { { crate::code_loc::loc(SR_S2_C) } } }
            }
            p { class: "p-muted", { t!("sr-s2-p3") } }
        }

        // ── 3. The soft sheet over the fixed sphere ─────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sr-s3-title") } }
            p { class: "p-lead", { t!("sr-s3-p1") } }
            p { class: "p-muted", { t!("sr-s3-p2") } }
            div { class: "code-block",
                pre { "data-lang": "c", code { { crate::code_loc::loc(SR_S3_C) } } }
            }
            p { class: "p-muted", { t!("sr-s3-p3") } }
        }

        // ── 4. Mass ratio, contact stiffness, iterations ────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sr-s4-title") } }
            p { class: "p-lead", { t!("sr-s4-p1") } }
            p { class: "p-muted", { t!("sr-s4-p2") } }
            div { class: "code-block",
                pre { "data-lang": "c", code { { crate::code_loc::loc(SR_S4_C) } } }
            }
            p { class: "p-muted", { t!("sr-s4-p3") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("sr-s4-th1") } }
                        th { { t!("sr-s4-th2") } }
                        th { { t!("sr-s4-th3") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("sr-s4-r1c1") } }
                            td { { t!("sr-s4-r1c2") } }
                            td { { t!("sr-s4-r1c3") } }
                        }
                        tr {
                            td { { t!("sr-s4-r2c1") } }
                            td { { t!("sr-s4-r2c2") } }
                            td { { t!("sr-s4-r2c3") } }
                        }
                        tr {
                            td { { t!("sr-s4-r3c1") } }
                            td { { t!("sr-s4-r3c2") } }
                            td { { t!("sr-s4-r3c3") } }
                        }
                        tr {
                            td { { t!("sr-s4-r4c1") } }
                            td { { t!("sr-s4-r4c2") } }
                            td { { t!("sr-s4-r4c3") } }
                        }
                        tr {
                            td { { t!("sr-s4-r5c1") } }
                            td { { t!("sr-s4-r5c2") } }
                            td { { t!("sr-s4-r5c3") } }
                        }
                    }
                }
            }
        }

        // ── 5. The complete scene, four hosts ───────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sr-s5-title") } }
            p { class: "p-lead", { t!("sr-s5-p1") } }
            div { class: "code-lang-group",
                pre { "data-lang": "c", code { { crate::code_loc::loc(SR_MAIN_C) } } }
                pre { "data-lang": "jni", code { { crate::code_loc::loc(SR_MAIN_JNI) } } }
                pre { "data-lang": "ffm", code { { crate::code_loc::loc(SR_MAIN_FFM) } } }
                pre { "data-lang": "rust", code { { crate::code_loc::loc(SR_MAIN_RUST) } } }
            }
            p { class: "p-muted", { t!("sr-s5-p2") } }
            p { class: "p-muted", { t!("sr-s5-p3") } }
        }

        }
    }
}
