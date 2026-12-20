use dioxus::prelude::*;
use dioxus_i18n::t;

// The snippets stay in module-level constants: a literal inside `rsx!` is parsed
// as a format string, so a C or Java brace would start an interpolation. Every C
// name below is a published entry of the generated header (`include/rigid_body.h`);
// every Java name is a published method of `MPSNative` (mps-jni). The FFM block
// describes the C structs as `MemoryLayout`s, which are validated against the
// header's field order and padding — see the notes file for the offsets.

const FF_S1_C: &str = r##"// ⟦一个结构体、四个力块和一个总开关。全零结构体是合法的|One struct, four force blocks and one master flag. A zeroed struct is a valid⟧
// ⟦定律，所有块关闭；总开关 enabled 决定世界是否|law with everything off; the master flag enabled decides whether the world⟧
// ⟦保留它。|keeps it at all.⟧
struct ExternalForceLaw law = { 0 };

law.enabled = Bool_TRUE;                                  // ⟦安装该定律处|the law is installed⟧
law.buoyancy_enabled = Bool_TRUE;
law.buoyancy_gravity = (struct Vec3){ 0.0, -9.81, 0.0 };  // ⟦方向和正负号|direction and sign⟧
law.fluid_density = 1000.0;                               // ⟦kg / m^3|kg / m^3⟧
law.displaced_volume = 1.0;                               // ⟦m^3|m^3⟧

law.electromagnetic_enabled = Bool_TRUE;
law.charge = 1.0e-3;                                      // ⟦C，含正负号|C, sign included⟧
law.electric_field = (struct Vec3){ 2.0, 0.0, 0.0 };      // ⟦V / m|V / m⟧
law.magnetic_field = (struct Vec3){ 0.0, 0.0, 5.0 };      // ⟦T|T⟧

law.elastic_enabled = Bool_TRUE;
law.spring_anchor = (struct Vec3){ 0.0, 1.0, 0.0 };
law.spring_stiffness = 40.0;                              // ⟦N / m|N / m⟧
law.spring_damping = 2.0;                                 // ⟦N s / m|N s / m⟧

law.gravity_enabled = Bool_TRUE;                          // ⟦一个固定源|one fixed source⟧
law.gravity_source = (struct Vec3){ 0.0, 0.0, 0.0 };
law.gravitational_parameter = 1.0e6;                      // ⟦GM, m^3 / s^2|GM, m^3 / s^2⟧

if (!world_set_external_force_law(world, law)._0) {
    // ⟦被拒绝：非有限值，或负的密度 / 体积 / 刚度 / GM|rejected: a non-finite value, or a negative density / volume / stiffness / GM⟧
}

// ⟦读取函数把已安装的定律复制出来；清空后的世界读回全零。|The getter copies the installed law out; a cleared world reads back zeroed.⟧
// ⟦与碰撞掩码不同，这里的每个字段都可读。|Unlike the collision masks, every field here is readable.⟧
struct ExternalForceLaw readback;
world_get_external_force_law(world, &readback);

world_clear_external_force_law(world);                    // ⟦下一步不再受力|no force from the next step⟧"##;

const FF_S2_C: &str = r##"// ⟦一个排开 1 m^3 水的 1 m 立方体。|A 1 m crate that displaces 1 m^3 of water.⟧
struct WorldHandle *water = world_create((struct Vec3){ 0.0, -9.81, 0.0 });

struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(BodyStatus_Dynamic);
rigid_body_builder_set_translation(builder, (struct Vec3){ 0.0, 2.0, 0.0 });
RigidBodyHandleRaw crate = world_insert_rigid_body(water, rigid_body_builder_build(builder));

struct ColliderBuilderHandle *hull = collider_builder_create_ex(
    (struct ShapeDesc){ ShapeType_Cuboid, 0.5, 0.5, 0.5, 0.0 });
collider_builder_set_density(hull, 500.0);                // ⟦1 m^3 at 500 kg/m^3 = 500 kg|1 m^3 at 500 kg/m^3 = 500 kg⟧
world_insert_collider_with_parent(water, collider_builder_build(hull), crate);

struct ExternalForceLaw buoyancy = { 0 };
buoyancy.enabled = Bool_TRUE;
buoyancy.buoyancy_enabled = Bool_TRUE;
buoyancy.buoyancy_gravity = (struct Vec3){ 0.0, -9.81, 0.0 };
buoyancy.fluid_density = 1000.0;
buoyancy.displaced_volume = 1.0;
if (!world_set_external_force_law(water, buoyancy)._0) {
    // ⟦last_error_code() = 2 (ERR_INVALID_ARGUMENT)|last_error_code() = 2 (ERR_INVALID_ARGUMENT)⟧
}

// ⟦力 = -buoyancy_gravity * density * volume = 沿 +y 的 +9810 N，施加到|Force = -buoyancy_gravity * density * volume = +9810 N along +y, applied to⟧
// ⟦每个动态刚体。重量为 500 kg * 9.81 = 4905 N，所以净力为向上的 4905 N。|every dynamic body. Weight is 500 kg * 9.81 = 4905 N, so the net is 4905 N up.⟧
for (int i = 0; i < 60; ++i) {
    world_step(water, 1.0 / 60.0);
}

struct Vec3 p;
rigid_body_get_translation_out(water, crate, &p);
// ⟦p.y 升高且立方体仍在上升：这里没有水面。|p.y rose and the crate is still climbing: there is no water surface here.⟧"##;

const FF_S3_C: &str = r##"// ⟦交叉场中的带电粒子：E 沿 +x，B 沿 +z，初始 v 沿 +x。|A charged particle in crossed fields: E along +x, B along +z, initial v along +x.⟧
struct WorldHandle *vacuum = world_create((struct Vec3){ 0.0, 0.0, 0.0 });   // ⟦不受重力|no weight⟧

struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(BodyStatus_Dynamic);
rigid_body_builder_set_translation(builder, (struct Vec3){ 0.0, 0.0, 0.0 });
rigid_body_builder_set_linvel(builder, (struct Vec3){ 1.0, 0.0, 0.0 });
RigidBodyHandleRaw ion = world_insert_rigid_body(vacuum, rigid_body_builder_build(builder));

struct ColliderBuilderHandle *ball =
    collider_builder_create_sphere((struct Sphere){ { 0.0, 0.0, 0.0 }, 0.05 });
collider_builder_set_density(ball, 500.0);                // ⟦r = 0.05 m 时为 0.26 kg|0.26 kg for r = 0.05 m⟧
world_insert_collider_with_parent(vacuum, collider_builder_build(ball), ion);

struct ExternalForceLaw em = { 0 };
em.enabled = Bool_TRUE;
em.electromagnetic_enabled = Bool_TRUE;
em.charge = 1.0;
em.electric_field = (struct Vec3){ 2.0, 0.0, 0.0 };
em.magnetic_field = (struct Vec3){ 0.0, 0.0, 5.0 };
world_set_external_force_law(vacuum, em);

// ⟦力 = charge * E + charge * (v x B)。当 v = (1,0,0)、B = (0,0,5) 时，|Force = charge * E + charge * (v x B). At v = (1,0,0) and B = (0,0,5) the⟧
// ⟦磁场项为 (0, -5, 0) N，垂直于 v，因此轨迹在|magnetic term is (0, -5, 0) N, perpendicular to v, so the track bends in the⟧
// ⟦xy 平面内弯曲，而 E 增加一个沿 +x 的漂移。|xy plane while E adds a drift along +x.⟧
for (int i = 0; i < 60; ++i) {
    world_step(vacuum, 1.0 / 60.0);
}

struct Vec3 v, p;
rigid_body_get_linvel_out(vacuum, ion, &v);
rigid_body_get_translation_out(vacuum, ion, &p);
// ⟦v.y 和 p.y 都为负：磁场项使速度发生了偏转。|v.y and p.y are both negative: the magnetic term turned the velocity.⟧"##;

const FF_S4_C: &str = r##"// ⟦成对引力是独立的世界级定律，不是 ExternalForceLaw 的一个块。|Pairwise gravity is its own world-level law, not a block of ExternalForceLaw.⟧

// ⟦质量来自碰撞体：r = 0.5 m 上以 1000 kg/m^3 计，每个刚体为 523.6 kg。|Mass comes from the colliders: 1000 kg/m^3 on r = 0.5 m is 523.6 kg per body.⟧
// ⟦质量仅来自 additional_mass 的刚体报告为 0 并被跳过。|A body whose mass came only from additional_mass reports 0 and is skipped.⟧
static RigidBodyHandleRaw cloud_body(struct WorldHandle *world, double x, double y, double z) {
    struct RigidBodyBuilderHandle *b = rigid_body_builder_create(BodyStatus_Dynamic);
    rigid_body_builder_set_translation(b, (struct Vec3){ x, y, z });
    RigidBodyHandleRaw body = world_insert_rigid_body(world, rigid_body_builder_build(b));
    struct ColliderBuilderHandle *c =
        collider_builder_create_sphere((struct Sphere){ { 0.0, 0.0, 0.0 }, 0.5 });
    collider_builder_set_density(c, 1000.0);
    world_insert_collider_with_parent(world, collider_builder_build(c), body);
    return body;
}

// ⟦场景：一个定律，以及它要拉在一起的三份质量。|The scene: one law, then the three masses it will pull together.⟧
struct WorldHandle *cloud = world_create((struct Vec3){ 0.0, 0.0, 0.0 });

struct NewtonGravityLaw pull = { 0 };
pull.enabled = Bool_TRUE;
pull.gravitational_constant = 1.0e-3;   // ⟦场景尺度，不是真实的 6.67430e-11|scene scale, not the real 6.67430e-11⟧
pull.min_distance = 0.05;               // ⟦1 / r^2 分母的下限|floor under the 1 / r^2 denominator⟧
pull.max_distance = 0.0;                // ⟦0 = 不设距离截断|0 = no distance cut-off⟧
world_set_newton_gravity_law(cloud, pull);

cloud_body(cloud, 0.0, 0.0, 0.0);
cloud_body(cloud, 2.0, 0.0, 0.0);
cloud_body(cloud, 0.0, 2.0, 0.0);

// ⟦力 = 沿连线的 G * m1 * m2 / r^2，每对只计算一次|Force = G * m1 * m2 / r^2 along the connecting line, evaluated once per pair⟧
// ⟦在上三角上计算，并按牛顿第三定律对称写入。|on the upper triangle and written symmetrically by Newton's third law.⟧
for (int i = 0; i < 120; ++i) {
    world_step(cloud, 1.0 / 60.0);
}
// ⟦现在每对距离都比开始时小：云团在收缩。|Every pair distance is now smaller than at the start: the cloud contracts.⟧"##;

const FF_S5_C: &str = r##"// ⟦步进后读取一次：报告描述刚刚执行的那一步。|One read after the step: the report describes the step that just ran.⟧
struct CustomPhysicsReport report;
if (!world_get_custom_physics_report(world, &report)._0) {
    // ⟦空输出指针时 last_error_code() = 2|last_error_code() = 2 for a null out pointer⟧
}

printf("bodies %u, force bodies %u, external force %.1f %.1f %.1f N, Re max %.1f\n",
       report.body_count,
       report.external_force_body_count,
       report.total_external_force.x,
       report.total_external_force.y,
       report.total_external_force.z,
       report.max_reynolds_number);

// ⟦计数器是只读的：没有按力类型查询的接口，没有重置调用，|The counters are read-only: there is no per-force-type query, no reset call,⟧
// ⟦也无法询问“刚体 N 上的力”——只有这份整步汇总。|and no way to ask for "the force on body N" - only this step-wide summary.⟧"##;

const FF_MAIN_C: &str = r##"// ⟦forcefield.c - 三个世界，各一个定律，回读报告计数器。|forcefield.c - three worlds, one law each, the report counters read back.⟧
// ⟦构建：cc forcefield.c -I crates/mps-core/include -L target/release -lmps|build: cc forcefield.c -I crates/mps-core/include -L target/release -lmps⟧
#include <stdio.h>
#include "rigid_body.h"

static struct Vec3 v3(double x, double y, double z) {
    struct Vec3 v = { x, y, z };
    return v;
}

static RigidBodyHandleRaw add_body(struct WorldHandle *world, struct Vec3 at) {
    struct RigidBodyBuilderHandle *b = rigid_body_builder_create(BodyStatus_Dynamic);
    rigid_body_builder_set_translation(b, at);
    return world_insert_rigid_body(world, rigid_body_builder_build(b));
}

static RigidBodyHandleRaw add_box(struct WorldHandle *world, struct Vec3 at,
                                  double half, double density) {
    RigidBodyHandleRaw body = add_body(world, at);
    struct ColliderBuilderHandle *c =
        collider_builder_create_ex((struct ShapeDesc){ ShapeType_Cuboid, half, half, half, 0.0 });
    collider_builder_set_density(c, density);
    world_insert_collider_with_parent(world, collider_builder_build(c), body);
    return body;
}

static RigidBodyHandleRaw add_ball(struct WorldHandle *world, struct Vec3 at,
                                   double radius, double density) {
    RigidBodyHandleRaw body = add_body(world, at);
    struct ColliderBuilderHandle *c =
        collider_builder_create_sphere((struct Sphere){ { 0.0, 0.0, 0.0 }, radius });
    collider_builder_set_density(c, density);
    world_insert_collider_with_parent(world, collider_builder_build(c), body);
    return body;
}

static struct Vec3 position(const struct WorldHandle *world, RigidBodyHandleRaw body) {
    struct Vec3 p;
    rigid_body_get_translation_out(world, body, &p);
    return p;
}

static void print_report(const char *label, const struct WorldHandle *world) {
    struct CustomPhysicsReport r;
    if (!world_get_custom_physics_report(world, &r)._0) {
        printf("%s: report refused, error %u\n", label, last_error_code());
        return;
    }
    printf("%s: bodies %u, force bodies %u, total force (%.1f, %.1f, %.1f) N\n",
           label, r.body_count, r.external_force_body_count,
           r.total_external_force.x, r.total_external_force.y, r.total_external_force.z);
}

int main(void) {
    // ⟦场景 1：浮力。密度和排开体积是世界数据。|Scene 1: buoyancy. Density and displaced volume are world data.⟧
    struct WorldHandle *water = world_create(v3(0.0, -9.81, 0.0));
    RigidBodyHandleRaw crate = add_box(water, v3(0.0, 2.0, 0.0), 0.5, 500.0);

    struct ExternalForceLaw buoyancy = { 0 };
    buoyancy.enabled = Bool_TRUE;
    buoyancy.buoyancy_enabled = Bool_TRUE;
    buoyancy.buoyancy_gravity = v3(0.0, -9.81, 0.0);
    buoyancy.fluid_density = 1000.0;
    buoyancy.displaced_volume = 1.0;
    if (!world_set_external_force_law(water, buoyancy)._0) return 1;

    // ⟦场景 2：电磁块。E 沿 +x，B 沿 +z，v0 沿 +x。|Scene 2: the electromagnetic block. E along +x, B along +z, v0 along +x.⟧
    struct WorldHandle *vacuum = world_create(v3(0.0, 0.0, 0.0));
    RigidBodyHandleRaw ion = add_ball(vacuum, v3(0.0, 0.0, 0.0), 0.05, 500.0);
    rigid_body_set_linvel(vacuum, ion, v3(1.0, 0.0, 0.0), Bool_TRUE);

    struct ExternalForceLaw em = { 0 };
    em.enabled = Bool_TRUE;
    em.electromagnetic_enabled = Bool_TRUE;
    em.charge = 1.0;
    em.electric_field = v3(2.0, 0.0, 0.0);
    em.magnetic_field = v3(0.0, 0.0, 5.0);
    if (!world_set_external_force_law(vacuum, em)._0) return 2;

    // ⟦场景 3：成对自引力，独立的定律和独立的 enabled 开关。|Scene 3: pairwise self-gravity, its own law and its own enabled flag.⟧
    struct WorldHandle *cloud = world_create(v3(0.0, 0.0, 0.0));
    add_ball(cloud, v3(0.0, 0.0, 0.0), 0.5, 1000.0);
    RigidBodyHandleRaw b = add_ball(cloud, v3(2.0, 0.0, 0.0), 0.5, 1000.0);
    add_ball(cloud, v3(0.0, 2.0, 0.0), 0.5, 1000.0);

    struct NewtonGravityLaw pull = { 0 };
    pull.enabled = Bool_TRUE;
    pull.gravitational_constant = 1.0e-3;   // ⟦场景尺度，不是 6.67430e-11|scene scale, not 6.67430e-11⟧
    pull.min_distance = 0.05;
    pull.max_distance = 0.0;                // ⟦不设截断|no cut-off⟧
    if (!world_set_newton_gravity_law(cloud, pull)._0) return 3;

    struct Vec3 before = position(cloud, b);
    for (int i = 0; i < 120; ++i) {
        world_step(water, 1.0 / 60.0);
        world_step(vacuum, 1.0 / 60.0);
        world_step(cloud, 1.0 / 60.0);
    }
    struct Vec3 after = position(cloud, b);

    struct Vec3 crate_p = position(water, crate);
    struct Vec3 ion_p = position(vacuum, ion);
    struct Vec3 ion_v;
    rigid_body_get_linvel_out(vacuum, ion, &ion_v);

    printf("crate y %.3f m\n", crate_p.y);
    printf("ion x %.3f y %.3f, vy %.3f m/s\n", ion_p.x, ion_p.y, ion_v.y);
    printf("cloud body 2 x %.3f -> %.3f m\n", before.x, after.x);

    print_report("water", water);
    print_report("vacuum", vacuum);
    print_report("cloud", cloud);

    world_destroy(water);
    world_destroy(vacuum);
    world_destroy(cloud);
    return 0;
}"##;

const FF_MAIN_JNI: &str = r##"// ⟦ForceField.java - 通过 MPSNative 实现的同三个世界。|ForceField.java - the same three worlds through MPSNative.⟧
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class ForceField {
    private static final int DYNAMIC = 0;   // ⟦BodyStatus_Dynamic|BodyStatus_Dynamic⟧
    private static final int BALL = 0;      // ⟦ShapeType_Ball|ShapeType_Ball⟧
    private static final int CUBOID = 1;    // ⟦ShapeType_Cuboid|ShapeType_Cuboid⟧

    // ⟦位置参数顺序固定，复制自 worldSetExternalForceLaw 的声明：|One positional order, copied from the worldSetExternalForceLaw declaration:⟧
    // ⟦gravity, density, volume, buoyancy, charge, E, B, em, spring, gravity, enabled.|gravity, density, volume, buoyancy, charge, E, B, em, spring, gravity, enabled.⟧
    private static boolean installLaw(long world,
            double bgx, double bgy, double bgz, double density, double volume, int buoyancy,
            double charge, double ex, double ey, double ez,
            double mx, double my, double mz, int em,
            double sx, double sy, double sz, double stiffness, double damping, int elastic,
            double gx, double gy, double gz, double gm, int gravity) {
        return worldSetExternalForceLaw(world, bgx, bgy, bgz, density, volume, buoyancy,
                charge, ex, ey, ez, mx, my, mz, em,
                sx, sy, sz, stiffness, damping, elastic,
                gx, gy, gz, gm, gravity, 1);       // ⟦总开关在最后|master flag last⟧
    }

    private static long body(long world, int shapeType, double a,
                             double x, double y, double z, double density) {
        long builder = rigidBodyBuilderCreate(DYNAMIC);
        rigidBodyBuilderSetTranslation(builder, x, y, z);
        long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
        long hull = shapeType == BALL
                ? colliderBuilderCreateSphere(0, 0, 0, a)
                : colliderBuilderCreateEx(CUBOID, a, a, a, 0.0);
        colliderBuilderSetDensity(hull, density);
        worldInsertColliderWithParent(world, colliderBuilderBuild(hull), body);
        return body;
    }

    public static void main(String[] args) {
        System.load(args[0]);                          // ⟦libmps.so / mps.dll|libmps.so / mps.dll⟧

        // ⟦1. 浮力：整个世界使用一个密度和一个排开体积。|1. Buoyancy: one density and one displaced volume for the whole world.⟧
        long water = worldCreate(0, -9.81, 0);
        long crate = body(water, CUBOID, 0.5, 0, 2, 0, 500.0);
        if (!installLaw(water, 0, -9.81, 0, 1000, 1.0, 1,
                0, 0, 0, 0, 0, 0, 0, 0,
                0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0))
            fail("buoyancy law");

        // ⟦2. 电磁块：电荷 1 C，E 沿 +x，B 沿 +z。|2. The electromagnetic block: charge 1 C, E along +x, B along +z.⟧
        long vacuum = worldCreate(0, 0, 0);
        long ion = body(vacuum, BALL, 0.05, 0, 0, 0, 500.0);
        rigidBodySetLinvel(vacuum, ion, 1, 0, 0, 1);
        if (!installLaw(vacuum, 0, 0, 0, 0, 0, 0,
                1.0, 2, 0, 0, 0, 0, 5, 1,
                0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0))
            fail("EM law");

        // ⟦3. 成对自引力：独立的定律，独立的开关。|3. Pairwise self-gravity: a separate law with a separate flag.⟧
        long cloud = worldCreate(0, 0, 0);
        long a = body(cloud, BALL, 0.5, 0, 0, 0, 1000.0);
        long b = body(cloud, BALL, 0.5, 2, 0, 0, 1000.0);
        long c = body(cloud, BALL, 0.5, 0, 2, 0, 1000.0);
        if (!worldSetNewtonGravityLaw(cloud, 1.0e-3, 0.05, 0.0, 1))
            fail("gravity law");

        // ⟦每个世界都在同一个循环中推进：120 步为两秒。|Every world advances in the same loop: 120 steps are two seconds.⟧
        for (int i = 0; i < 120; i++) {
            worldStep(water, 1.0 / 60.0);
            worldStep(vacuum, 1.0 / 60.0);
            worldStep(cloud, 1.0 / 60.0);
        }

        try (Arena arena = Arena.ofConfined()) {
            MemorySegment p = arena.allocate(24);      // ⟦Vec3 = 3 x f64|Vec3 = 3 x f64⟧
            rigidBodyGetTranslationOut(water, crate, p.address());
            System.out.printf("crate y %.3f m%n", p.get(ValueLayout.JAVA_DOUBLE, 8));
            rigidBodyGetTranslationOut(vacuum, ion, p.address());
            System.out.printf("ion x %.3f y %.3f%n",
                    p.get(ValueLayout.JAVA_DOUBLE, 0), p.get(ValueLayout.JAVA_DOUBLE, 8));
            rigidBodyGetTranslationOut(cloud, b, p.address());
            System.out.printf("cloud body 2 x %.3f m%n", p.get(ValueLayout.JAVA_DOUBLE, 0));
        }

        // ⟦这里不读报告：MPSNative 导出了 worldSetExternalForceLaw、|No report read here: MPSNative exports worldSetExternalForceLaw,⟧
        // ⟦worldClearExternalForceLaw 和 worldSetNewtonGravityLaw，但没有读取|worldClearExternalForceLaw and worldSetNewtonGravityLaw, but no getter⟧
        // ⟦定律的函数，也没有读取自定义物理报告的函数。|for the law and no getter for the custom-physics report.⟧
        worldDestroy(water);
        worldDestroy(vacuum);
        worldDestroy(cloud);
    }

    private static void fail(String what) {
        throw new IllegalStateException(what + ": " + abiLastErrorCode());
    }
}"##;

const FF_MAIN_FFM: &str = r##"// ⟦ForceFieldFfm.java - Java 22 FFM 向下调用；没有 JNI 声明，也没有头文件。|ForceFieldFfm.java - Java 22 FFM downcalls; no JNI declarations, no headers.⟧
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.MemoryLayout;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.SymbolLookup;
import java.lang.invoke.MethodHandle;

import static java.lang.foreign.ValueLayout.ADDRESS;
import static java.lang.foreign.ValueLayout.JAVA_BYTE;
import static java.lang.foreign.ValueLayout.JAVA_DOUBLE;
import static java.lang.foreign.ValueLayout.JAVA_INT;
import static java.lang.foreign.ValueLayout.JAVA_LONG;

public final class ForceFieldFfm {
    private static final Linker LINKER = Linker.nativeLinker();
    private static final SymbolLookup LOOKUP = SymbolLookup.loaderLookup();

    private static final MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);
    private static final MemoryLayout VEC3 =
            MemoryLayout.structLayout(JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE);
    private static final MemoryLayout SHAPE = MemoryLayout.structLayout(
            JAVA_INT.withName("shape_type"), MemoryLayout.paddingLayout(4),
            JAVA_DOUBLE.withName("a"), JAVA_DOUBLE.withName("b"),
            JAVA_DOUBLE.withName("c"), JAVA_DOUBLE.withName("d"));

    // ⟦struct ExternalForceLaw：五个单字节标志，各自补足到|struct ExternalForceLaw: five one-byte flags, each padded into its own⟧
    // ⟦八字节槽位，以及 21 个 double（总共 208 字节）。|eight-byte slot, and 21 doubles (208 bytes in full).⟧
    private static final MemoryLayout LAW = MemoryLayout.structLayout(
            JAVA_BYTE.withName("buoyancy_enabled"), MemoryLayout.paddingLayout(7),
            JAVA_DOUBLE.withName("fluid_density"),
            JAVA_DOUBLE.withName("displaced_volume"),
            JAVA_DOUBLE.withName("buoyancy_gravity_x"),
            JAVA_DOUBLE.withName("buoyancy_gravity_y"),
            JAVA_DOUBLE.withName("buoyancy_gravity_z"),
            JAVA_BYTE.withName("electromagnetic_enabled"), MemoryLayout.paddingLayout(7),
            JAVA_DOUBLE.withName("charge"),
            JAVA_DOUBLE.withName("electric_x"),
            JAVA_DOUBLE.withName("electric_y"),
            JAVA_DOUBLE.withName("electric_z"),
            JAVA_DOUBLE.withName("magnetic_x"),
            JAVA_DOUBLE.withName("magnetic_y"),
            JAVA_DOUBLE.withName("magnetic_z"),
            JAVA_BYTE.withName("elastic_enabled"), MemoryLayout.paddingLayout(7),
            JAVA_DOUBLE.withName("spring_anchor_x"),
            JAVA_DOUBLE.withName("spring_anchor_y"),
            JAVA_DOUBLE.withName("spring_anchor_z"),
            JAVA_DOUBLE.withName("spring_stiffness"),
            JAVA_DOUBLE.withName("spring_damping"),
            JAVA_BYTE.withName("gravity_enabled"), MemoryLayout.paddingLayout(7),
            JAVA_DOUBLE.withName("gravity_source_x"),
            JAVA_DOUBLE.withName("gravity_source_y"),
            JAVA_DOUBLE.withName("gravity_source_z"),
            JAVA_DOUBLE.withName("gravitational_parameter"),
            JAVA_BYTE.withName("enabled"), MemoryLayout.paddingLayout(7));

    // ⟦struct NewtonGravityLaw：三个 double 和一个标志（32 字节）。|struct NewtonGravityLaw: three doubles and one flag (32 bytes).⟧
    private static final MemoryLayout NEWTON = MemoryLayout.structLayout(
            JAVA_DOUBLE.withName("gravitational_constant"),
            JAVA_DOUBLE.withName("min_distance"),
            JAVA_DOUBLE.withName("max_distance"),
            JAVA_BYTE.withName("enabled"), MemoryLayout.paddingLayout(7));

    // ⟦struct CustomPhysicsReport：三个 u32、四字节填充、七个 double。|struct CustomPhysicsReport: three u32, four bytes of padding, seven doubles.⟧
    private static final MemoryLayout REPORT = MemoryLayout.structLayout(
            JAVA_INT.withName("body_count"),
            JAVA_INT.withName("drag_body_count"),
            JAVA_INT.withName("external_force_body_count"),
            MemoryLayout.paddingLayout(4),
            JAVA_DOUBLE.withName("total_drag_x"),
            JAVA_DOUBLE.withName("total_drag_y"),
            JAVA_DOUBLE.withName("total_drag_z"),
            JAVA_DOUBLE.withName("total_external_x"),
            JAVA_DOUBLE.withName("total_external_y"),
            JAVA_DOUBLE.withName("total_external_z"),
            JAVA_DOUBLE.withName("max_reynolds_number"));

    private static MethodHandle find(String symbol, MemoryLayout result, MemoryLayout... args) {
        return LINKER.downcallHandle(LOOKUP.find(symbol).orElseThrow(),
                FunctionDescriptor.of(result, args));
    }

    private static MethodHandle findVoid(String symbol, MemoryLayout... args) {
        return LINKER.downcallHandle(LOOKUP.find(symbol).orElseThrow(),
                FunctionDescriptor.ofVoid(args));
    }

    private static long at(MemoryLayout layout, String field) {
        return layout.byteOffset(MemoryLayout.PathElement.groupElement(field));
    }

    private static MemorySegment vec3(Arena arena, double x, double y, double z) {
        MemorySegment v = arena.allocate(VEC3);
        v.set(JAVA_DOUBLE, 0L, x);
        v.set(JAVA_DOUBLE, 8L, y);
        v.set(JAVA_DOUBLE, 16L, z);
        return v;
    }

    // ⟦句柄在 System.load 之后集中解析：在导出它的库加载之前|The handles are resolved in one place, after System.load: a symbol cannot be⟧
    // ⟦无法找到符号，所以这个类在 main 内部|found before the library that exports it is loaded, so this class is⟧
    // ⟦实例化，而不是作为外部类的静态字段。|instantiated inside main instead of as a static field of the outer class.⟧
    private static final class Native {
        final MethodHandle createWorld = find("world_create", ADDRESS, VEC3);
        final MethodHandle destroyWorld = findVoid("world_destroy", ADDRESS);
        final MethodHandle step = findVoid("world_step", ADDRESS, JAVA_DOUBLE);
        final MethodHandle createBody = find("rigid_body_builder_create", ADDRESS, JAVA_INT);
        final MethodHandle setTranslation = findVoid("rigid_body_builder_set_translation",
                ADDRESS, VEC3);
        final MethodHandle setLinvel = findVoid("rigid_body_builder_set_linvel", ADDRESS, VEC3);
        final MethodHandle buildBody = find("rigid_body_builder_build", ADDRESS, ADDRESS);
        final MethodHandle insertBody = find("world_insert_rigid_body", JAVA_LONG, ADDRESS, ADDRESS);
        final MethodHandle createCollider = find("collider_builder_create_ex", ADDRESS, SHAPE);
        final MethodHandle setDensity = findVoid("collider_builder_set_density",
                ADDRESS, JAVA_DOUBLE);
        final MethodHandle buildCollider = find("collider_builder_build", ADDRESS, ADDRESS);
        final MethodHandle insertCollider = find("world_insert_collider_with_parent", JAVA_LONG,
                ADDRESS, ADDRESS, JAVA_LONG);
        final MethodHandle setLaw = find("world_set_external_force_law", BOOL, ADDRESS, LAW);
        final MethodHandle setNewton = find("world_set_newton_gravity_law", BOOL, ADDRESS, NEWTON);
        final MethodHandle getReport = find("world_get_custom_physics_report",
                BOOL, ADDRESS, ADDRESS);
        final MethodHandle getTranslation = findVoid("rigid_body_get_translation_out",
                ADDRESS, JAVA_LONG, ADDRESS);

        // ⟦一个刚体：builder、碰撞体（shape_type 1 = 长方体，0 = 球体）、密度、|One body: builder, collider (shape_type 1 = cuboid, 0 = ball), density,⟧
        // ⟦插入、初始速度。|insertion, initial velocity.⟧
        long body(Arena arena, MemorySegment world, int shapeType, double a,
                  double x, double y, double z, double density,
                  double vx, double vy, double vz) throws Throwable {
            MemorySegment builder = (MemorySegment) createBody.invokeExact(0);   // ⟦动态|dynamic⟧
            setTranslation.invokeExact(builder, vec3(arena, x, y, z));
            setLinvel.invokeExact(builder, vec3(arena, vx, vy, vz));
            MemorySegment shape = arena.allocate(SHAPE);
            shape.set(JAVA_INT, at(SHAPE, "shape_type"), shapeType);
            shape.set(JAVA_DOUBLE, at(SHAPE, "a"), a);
            MemorySegment collider = (MemorySegment) createCollider.invokeExact(shape);
            setDensity.invokeExact(collider, density);
            MemorySegment memory = (MemorySegment) buildBody.invokeExact(builder);
            long handle = (long) insertBody.invokeExact(world, memory);
            MemorySegment built = (MemorySegment) buildCollider.invokeExact(collider);
            insertCollider.invokeExact(world, built, handle);
            return handle;
        }
    }

    public static void main(String[] args) throws Throwable {
        System.load(args[0]);        // ⟦mps_ffm.dll：探测入口加上 mps-core 入口|mps_ffm.dll: the probe plus the mps-core entries⟧
        try (Arena arena = Arena.ofConfined()) {
            // ⟦拒绝猜测：先由探测给出答案，再调用其他任何东西。|Refuse to guess: the probe answers before anything else is called.⟧
            MethodHandle supportsFfm = find("abi_supports_ffm", BOOL);
            MemorySegment yes = (MemorySegment) supportsFfm.invokeExact();
            if (yes.get(JAVA_BYTE, 0L) == 0) throw new IllegalStateException("no FFM surface");

            Native n = new Native();

            // ⟦1. 浮力：先建立方体，再建一个只启用该块的定律。|1. Buoyancy: the crate, then one law with only that block enabled.⟧
            MemorySegment water = (MemorySegment) n.createWorld.invokeExact(vec3(arena, 0, -9.81, 0));
            long crate = n.body(arena, water, 1, 0.5, 0, 2, 0, 500.0, 0, 0, 0);
            MemorySegment buoyancy = arena.allocate(LAW);          // ⟦全零：所有块关闭|zeroed: all blocks off⟧
            buoyancy.set(JAVA_BYTE, at(LAW, "buoyancy_enabled"), (byte) 1);
            buoyancy.set(JAVA_DOUBLE, at(LAW, "fluid_density"), 1000.0);
            buoyancy.set(JAVA_DOUBLE, at(LAW, "displaced_volume"), 1.0);
            buoyancy.set(JAVA_DOUBLE, at(LAW, "buoyancy_gravity_y"), -9.81);
            buoyancy.set(JAVA_BYTE, at(LAW, "enabled"), (byte) 1);
            if (((MemorySegment) n.setLaw.invokeExact(water, buoyancy)).get(JAVA_BYTE, 0L) == 0)
                throw new IllegalStateException("buoyancy law");

            // ⟦2. 电磁块：电荷 1 C，E 沿 +x，B 沿 +z。|2. The electromagnetic block: charge 1 C, E along +x, B along +z.⟧
            MemorySegment vacuum = (MemorySegment) n.createWorld.invokeExact(vec3(arena, 0, 0, 0));
            long ion = n.body(arena, vacuum, 0, 0.05, 0, 0, 0, 500.0, 1, 0, 0);
            MemorySegment em = arena.allocate(LAW);
            em.set(JAVA_DOUBLE, at(LAW, "charge"), 1.0);
            em.set(JAVA_DOUBLE, at(LAW, "electric_x"), 2.0);
            em.set(JAVA_DOUBLE, at(LAW, "magnetic_z"), 5.0);
            em.set(JAVA_BYTE, at(LAW, "electromagnetic_enabled"), (byte) 1);
            em.set(JAVA_BYTE, at(LAW, "enabled"), (byte) 1);
            if (((MemorySegment) n.setLaw.invokeExact(vacuum, em)).get(JAVA_BYTE, 0L) == 0)
                throw new IllegalStateException("EM law");

            // ⟦3. 成对自引力：独立的结构体，独立的入口。|3. Pairwise self-gravity: a separate struct, a separate entry.⟧
            MemorySegment cloud = (MemorySegment) n.createWorld.invokeExact(vec3(arena, 0, 0, 0));
            n.body(arena, cloud, 0, 0.5, 0, 0, 0, 1000.0, 0, 0, 0);
            long b = n.body(arena, cloud, 0, 0.5, 2, 0, 0, 1000.0, 0, 0, 0);
            n.body(arena, cloud, 0, 0.5, 0, 2, 0, 1000.0, 0, 0, 0);
            MemorySegment newton = arena.allocate(NEWTON);
            newton.set(JAVA_DOUBLE, at(NEWTON, "gravitational_constant"), 1.0e-3);
            newton.set(JAVA_DOUBLE, at(NEWTON, "min_distance"), 0.05);
            newton.set(JAVA_BYTE, at(NEWTON, "enabled"), (byte) 1);
            if (((MemorySegment) n.setNewton.invokeExact(cloud, newton)).get(JAVA_BYTE, 0L) == 0)
                throw new IllegalStateException("gravity law");

            for (int i = 0; i < 120; i++) {
                n.step.invokeExact(water, 1.0 / 60.0);
                n.step.invokeExact(vacuum, 1.0 / 60.0);
                n.step.invokeExact(cloud, 1.0 / 60.0);
            }

            MemorySegment p = arena.allocate(24);      // ⟦Vec3 = 3 x f64|Vec3 = 3 x f64⟧
            n.getTranslation.invokeExact(water, crate, p);
            System.out.printf("crate y %.3f m%n", p.get(JAVA_DOUBLE, 8L));
            n.getTranslation.invokeExact(vacuum, ion, p);
            System.out.printf("ion x %.3f y %.3f%n",
                    p.get(JAVA_DOUBLE, 0L), p.get(JAVA_DOUBLE, 8L));
            n.getTranslation.invokeExact(cloud, b, p);
            System.out.printf("cloud body 2 x %.3f m%n", p.get(JAVA_DOUBLE, 0L));

            // ⟦计数器通过同一个向下调用接口返回。|The counters come back through the same downcall surface.⟧
            MemorySegment report = arena.allocate(REPORT);
            if (((MemorySegment) n.getReport.invokeExact(cloud, report)).get(JAVA_BYTE, 0L) == 0)
                throw new IllegalStateException("report");
            System.out.printf("cloud: bodies %d, force bodies %d, total force %.1f %.1f %.1f N%n",
                    report.get(JAVA_INT, at(REPORT, "body_count")),
                    report.get(JAVA_INT, at(REPORT, "external_force_body_count")),
                    report.get(JAVA_DOUBLE, at(REPORT, "total_external_x")),
                    report.get(JAVA_DOUBLE, at(REPORT, "total_external_y")),
                    report.get(JAVA_DOUBLE, at(REPORT, "total_external_z")));

            n.destroyWorld.invokeExact(water);
            n.destroyWorld.invokeExact(vacuum);
            n.destroyWorld.invokeExact(cloud);
        }
    }
}"##;

const FF_MAIN_RUST: &str = r##"// ⟦forcefield.rs -- 三个世界、各一个定律，以 Rust 宿主实现：rigid_body.h 是|forcefield.rs -- three worlds, one law each, as a Rust host: rigid_body.h is⟧
// ⟦唯一的契约，因此五个结构体和每个入口都在此声明。|the only contract, so the five structs and every entry are declared here.⟧

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Bool {
    _0: u8,
}

const TRUE: Bool = Bool { _0: 1 };

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Vec3 {
    x: f64,
    y: f64,
    z: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct ShapeDesc {
    shape_type: u32, // ⟦第一个 double 之前有 4 字节填充|4 bytes of padding before the first double⟧
    a: f64,
    b: f64,
    c: f64,
    d: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Sphere {
    center: Vec3,
    radius: f64,
}

// ⟦五个单字节标志，各自补足到八字节槽位，以及 21 个 double。|Five one-byte flags, each padded into its own eight-byte slot, and 21 doubles.⟧
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct ExternalForceLaw {
    buoyancy_enabled: Bool,
    fluid_density: f64,
    displaced_volume: f64,
    buoyancy_gravity: Vec3,
    electromagnetic_enabled: Bool,
    charge: f64,
    electric_field: Vec3,
    magnetic_field: Vec3,
    elastic_enabled: Bool,
    spring_anchor: Vec3,
    spring_stiffness: f64,
    spring_damping: f64,
    gravity_enabled: Bool,
    gravity_source: Vec3,
    gravitational_parameter: f64,
    enabled: Bool,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct NewtonGravityLaw {
    gravitational_constant: f64,
    min_distance: f64,
    max_distance: f64, // ⟦0 = 不设截断|0 = no cut-off⟧
    enabled: Bool,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct CustomPhysicsReport {
    body_count: u32,
    drag_body_count: u32,
    external_force_body_count: u32,
    total_drag_force: Vec3,
    total_external_force: Vec3,
    max_reynolds_number: f64,
}

#[repr(C)]
struct WorldHandle {
    _private: [u8; 0],
}

#[repr(C)]
struct RigidBodyBuilderHandle {
    _private: [u8; 0],
}

#[repr(C)]
struct RigidBodyMemHandle {
    _private: [u8; 0],
}

#[repr(C)]
struct ColliderBuilderHandle {
    _private: [u8; 0],
}

#[repr(C)]
struct ColliderMemHandle {
    _private: [u8; 0],
}

unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn world_step(world: *mut WorldHandle, delta_seconds: f64);
    fn rigid_body_builder_create(status: u32) -> *mut RigidBodyBuilderHandle;
    fn rigid_body_builder_set_translation(builder: *mut RigidBodyBuilderHandle, translation: Vec3);
    fn rigid_body_builder_build(
        builder: *mut RigidBodyBuilderHandle,
    ) -> *mut RigidBodyMemHandle;
    fn world_insert_rigid_body(
        world: *mut WorldHandle,
        memory_handle: *mut RigidBodyMemHandle,
    ) -> u64;
    fn collider_builder_create_ex(shape_desc: ShapeDesc) -> *mut ColliderBuilderHandle;
    fn collider_builder_create_sphere(sphere: Sphere) -> *mut ColliderBuilderHandle;
    fn collider_builder_set_density(builder: *mut ColliderBuilderHandle, density: f64);
    fn collider_builder_build(
        builder: *mut ColliderBuilderHandle,
    ) -> *mut ColliderMemHandle;
    fn world_insert_collider_with_parent(
        world: *mut WorldHandle,
        memory_handle: *mut ColliderMemHandle,
        parent: u64,
    ) -> u64;
    fn world_set_external_force_law(world: *mut WorldHandle, law: ExternalForceLaw) -> Bool;
    fn world_set_newton_gravity_law(world: *mut WorldHandle, law: NewtonGravityLaw) -> Bool;
    fn world_get_custom_physics_report(
        world: *const WorldHandle,
        out_report: *mut CustomPhysicsReport,
    ) -> Bool;
    fn rigid_body_set_linvel(
        world: *mut WorldHandle,
        handle: u64,
        linvel: Vec3,
        wake_up: Bool,
    ) -> Bool;
    fn rigid_body_get_translation_out(
        world: *const WorldHandle,
        handle: u64,
        out_translation: *mut Vec3,
    );
    fn rigid_body_get_linvel_out(world: *const WorldHandle, handle: u64, out_linvel: *mut Vec3);
    fn last_error_code() -> u32;
}

fn v3(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3 { x, y, z }
}

fn add_body(world: *mut WorldHandle, at: Vec3) -> u64 {
    unsafe {
        let b = rigid_body_builder_create(0); // ⟦BodyStatus_Dynamic|BodyStatus_Dynamic⟧
        rigid_body_builder_set_translation(b, at);
        world_insert_rigid_body(world, rigid_body_builder_build(b))
    }
}

fn add_box(world: *mut WorldHandle, at: Vec3, half: f64, density: f64) -> u64 {
    unsafe {
        let body = add_body(world, at);
        let c = collider_builder_create_ex(ShapeDesc {
            shape_type: 1, // ⟦ShapeType_Cuboid|ShapeType_Cuboid⟧
            a: half,
            b: half,
            c: half,
            d: 0.0,
        });
        collider_builder_set_density(c, density);
        world_insert_collider_with_parent(world, collider_builder_build(c), body);
        body
    }
}

fn add_ball(world: *mut WorldHandle, at: Vec3, radius: f64, density: f64) -> u64 {
    unsafe {
        let body = add_body(world, at);
        let c = collider_builder_create_sphere(Sphere {
            center: v3(0.0, 0.0, 0.0),
            radius,
        });
        collider_builder_set_density(c, density);
        world_insert_collider_with_parent(world, collider_builder_build(c), body);
        body
    }
}

fn position(world: *const WorldHandle, body: u64) -> Vec3 {
    unsafe {
        let mut p = Vec3::default();
        rigid_body_get_translation_out(world, body, &mut p);
        p
    }
}

fn print_report(label: &str, world: *const WorldHandle) {
    unsafe {
        let mut r = CustomPhysicsReport::default();
        if world_get_custom_physics_report(world, &mut r)._0 == 0 {
            println!("{label}: report refused, error {}", last_error_code());
            return;
        }
        println!(
            "{label}: bodies {}, force bodies {}, total force ({:.1}, {:.1}, {:.1}) N",
            r.body_count,
            r.external_force_body_count,
            r.total_external_force.x,
            r.total_external_force.y,
            r.total_external_force.z
        );
    }
}

fn main() {
    unsafe {
        // ⟦场景 1：浮力。密度和排开体积是世界数据。|Scene 1: buoyancy. Density and displaced volume are world data.⟧
        let water = world_create(v3(0.0, -9.81, 0.0));
        let crate_body = add_box(water, v3(0.0, 2.0, 0.0), 0.5, 500.0);

        let buoyancy = ExternalForceLaw {
            buoyancy_enabled: TRUE,
            buoyancy_gravity: v3(0.0, -9.81, 0.0),
            fluid_density: 1000.0,
            displaced_volume: 1.0,
            enabled: TRUE,
            ..Default::default()
        };
        assert_ne!(world_set_external_force_law(water, buoyancy)._0, 0);

        // ⟦场景 2：电磁块。E 沿 +x，B 沿 +z，v0 沿 +x。|Scene 2: the electromagnetic block. E along +x, B along +z, v0 along +x.⟧
        let vacuum = world_create(v3(0.0, 0.0, 0.0));
        let ion = add_ball(vacuum, v3(0.0, 0.0, 0.0), 0.05, 500.0);
        assert_ne!(rigid_body_set_linvel(vacuum, ion, v3(1.0, 0.0, 0.0), TRUE)._0, 0);

        let em = ExternalForceLaw {
            electromagnetic_enabled: TRUE,
            charge: 1.0,
            electric_field: v3(2.0, 0.0, 0.0),
            magnetic_field: v3(0.0, 0.0, 5.0),
            enabled: TRUE,
            ..Default::default()
        };
        assert_ne!(world_set_external_force_law(vacuum, em)._0, 0);

        // ⟦场景 3：成对自引力，独立的定律和独立的 enabled 开关。|Scene 3: pairwise self-gravity, its own law and its own enabled flag.⟧
        let cloud = world_create(v3(0.0, 0.0, 0.0));
        add_ball(cloud, v3(0.0, 0.0, 0.0), 0.5, 1000.0);
        let b = add_ball(cloud, v3(2.0, 0.0, 0.0), 0.5, 1000.0);
        add_ball(cloud, v3(0.0, 2.0, 0.0), 0.5, 1000.0);

        let pull = NewtonGravityLaw {
            gravitational_constant: 1.0e-3, // ⟦场景尺度，不是 6.67430e-11|scene scale, not 6.67430e-11⟧
            min_distance: 0.05,
            max_distance: 0.0, // ⟦不设截断|no cut-off⟧
            enabled: TRUE,
        };
        assert_ne!(world_set_newton_gravity_law(cloud, pull)._0, 0);

        let before = position(cloud, b);
        for _ in 0..120 {
            world_step(water, 1.0 / 60.0);
            world_step(vacuum, 1.0 / 60.0);
            world_step(cloud, 1.0 / 60.0);
        }
        let after = position(cloud, b);

        let crate_p = position(water, crate_body);
        let ion_p = position(vacuum, ion);
        let mut ion_v = Vec3::default();
        rigid_body_get_linvel_out(vacuum, ion, &mut ion_v);

        println!("crate y {:.3} m", crate_p.y);
        println!("ion x {:.3} y {:.3}, vy {:.3} m/s", ion_p.x, ion_p.y, ion_v.y);
        println!("cloud body 2 x {:.3} -> {:.3} m", before.x, after.x);

        print_report("water", water);
        print_report("vacuum", vacuum);
        print_report("cloud", cloud);

        world_destroy(water);
        world_destroy(vacuum);
        world_destroy(cloud);
    }
}"##;

/// World-level forces — one `ExternalForceLaw` per world driving buoyancy, the
/// electromagnetic force, a spring and point gravity on every dynamic body, plus
/// the separate `NewtonGravityLaw` for pairwise self-gravity.
///
/// The prose is in `i18n/locales/*.ftl` (`ff-*`); every C name below is declared
/// in `crates/mps-core/include/rigid_body.h`, and every Java name is the
/// published JNI surface in `crates/mps-jni`.
pub fn ForceFieldTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-force-field", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("ff-tag") } }
                h1 { class: "page-title", { t!("ff-title") } }
                p { class: "page-desc", { t!("ff-desc") } }
            }
            div { class: "page-index", "T·41" }
        }

        p { class: "p-lead", { t!("ff-intro") } }

        // ── 1. The law and its blocks ───────────────────────────────────
        div { class: "section-card",
            h2 { class: "section-heading", { t!("ff-s1-title") } }
            p { class: "p-lead", { t!("ff-s1-lead") } }

            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("ff-s1-col-block") } }
                        th { { t!("ff-s1-col-fields") } }
                        th { { t!("ff-s1-col-force") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("ff-s1-r1-block") } }
                            td { { t!("ff-s1-r1-fields") } }
                            td { { t!("ff-s1-r1-force") } }
                        }
                        tr {
                            td { { t!("ff-s1-r2-block") } }
                            td { { t!("ff-s1-r2-fields") } }
                            td { { t!("ff-s1-r2-force") } }
                        }
                        tr {
                            td { { t!("ff-s1-r3-block") } }
                            td { { t!("ff-s1-r3-fields") } }
                            td { { t!("ff-s1-r3-force") } }
                        }
                        tr {
                            td { { t!("ff-s1-r4-block") } }
                            td { { t!("ff-s1-r4-fields") } }
                            td { { t!("ff-s1-r4-force") } }
                        }
                    }
                }
            }

            div { class: "code-block",
                pre { code { { crate::code_loc::loc(FF_S1_C) } } }
            }

            p { class: "p-muted", { t!("ff-s1-valid") } }
            p { class: "p-muted", { t!("ff-s1-read") } }
            p { class: "p-note", { t!("ff-s1-limit") } }
        }

        // ── 2. Buoyancy: the floating crate ─────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ff-s2-title") } }
            p { class: "p-lead", { t!("ff-s2-lead") } }

            div { class: "code-block",
                pre { code { { crate::code_loc::loc(FF_S2_C) } } }
            }

            p { class: "p-muted", { t!("ff-s2-mass") } }
            p { class: "p-muted", { t!("ff-s2-scope") } }

            div { class: "callout-note",
                p { { t!("ff-s2-limit") } }
            }
        }

        // ── 3. The electromagnetic force ────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ff-s3-title") } }
            p { class: "p-lead", { t!("ff-s3-lead") } }
            p { class: "p-muted", { t!("ff-s3-bend") } }

            div { class: "code-block",
                pre { code { { crate::code_loc::loc(FF_S3_C) } } }
            }

            p { class: "p-muted", { t!("ff-s3-mass") } }
            p { class: "p-note", { t!("ff-s3-limit") } }
        }

        // ── 4. Pairwise Newtonian gravity ───────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ff-s4-title") } }
            p { class: "p-lead", { t!("ff-s4-lead") } }

            div { class: "code-block",
                pre { code { { crate::code_loc::loc(FF_S4_C) } } }
            }

            p { class: "p-muted", { t!("ff-s4-pair") } }
            p { class: "p-muted", { t!("ff-s4-mass") } }

            div { class: "callout-note",
                p { { t!("ff-s4-limit") } }
            }
        }

        // ── 5. Reading the report back ──────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ff-s5-title") } }
            p { class: "p-lead", { t!("ff-s5-lead") } }

            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("ff-s5-col-field") } }
                        th { { t!("ff-s5-col-meaning") } }
                    } }
                    tbody {
                        tr {
                            td { "body_count" }
                            td { { t!("ff-s5-r1-meaning") } }
                        }
                        tr {
                            td { "drag_body_count" }
                            td { { t!("ff-s5-r2-meaning") } }
                        }
                        tr {
                            td { "external_force_body_count" }
                            td { { t!("ff-s5-r3-meaning") } }
                        }
                        tr {
                            td { "total_external_force" }
                            td { { t!("ff-s5-r4-meaning") } }
                        }
                        tr {
                            td { "total_drag_force" }
                            td { { t!("ff-s5-r5-meaning") } }
                        }
                        tr {
                            td { "max_reynolds_number" }
                            td { { t!("ff-s5-r6-meaning") } }
                        }
                    }
                }
            }

            div { class: "code-block",
                pre { code { { crate::code_loc::loc(FF_S5_C) } } }
            }

            p { class: "p-muted", { t!("ff-s5-count") } }
            p { class: "p-muted", { t!("ff-s5-stale") } }
            p { class: "p-muted", { t!("ff-s5-arena") } }

            div { class: "callout-note",
                p { { t!("ff-s5-jni") } }
            }
        }

        // ── 6. The same scene, three languages ──────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ff-s6-title") } }
            p { class: "p-lead", { t!("ff-s6-lead") } }
            p { class: "p-muted", { t!("ff-s6-c") } }

            div { class: "code-lang-group",
                pre { "data-lang": "c", code { { crate::code_loc::loc(FF_MAIN_C) } } }
                pre { "data-lang": "jni", code { { crate::code_loc::loc(FF_MAIN_JNI) } } }
                pre { "data-lang": "ffm", code { { crate::code_loc::loc(FF_MAIN_FFM) } } }
                pre { "data-lang": "rust", code { { crate::code_loc::loc(FF_MAIN_RUST) } } }
            }

            p { class: "p-muted", { t!("ff-s6-jni") } }
            p { class: "p-muted", { t!("ff-s6-ffm") } }
        }

        }
    }
}
