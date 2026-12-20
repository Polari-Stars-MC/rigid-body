use dioxus::prelude::*;
use dioxus_i18n::t;

// The Java stays in module-level constants: a literal inside `rsx!` is parsed as a
// format string, so the braces of a class body would start an interpolation.
// Every C name below is in the generated header; every Java name is a JNI entry
// in crates/mps-jni.

const RP_S1_PARTICLES: &str = r##"private static final int    NODES = 17;          // ⟦跨距上 16 段|16 segments across the span⟧
private static final double SPAN = 8.0;           // ⟦两个固定点之间的米数|metres between the two pins⟧
private static final double DECK_Y = 3.0;         // ⟦两个固定点的高度|height of both pins⟧
private static final double LINK_MASS = 0.5;      // ⟦一个自由绳索粒子|one free rope particle⟧

private static int build(long world) {
    // ⟦软体自带重力：世界的均匀重力不会|A soft body carries its own gravity: the world's uniform gravity is not⟧
    // ⟦施加到软体上，因此这个向量就是绳索所受的重力。|applied to soft bodies, so this vector is the one the rope falls under.⟧
    long created = softBodyCreate(world, 0, -9.81, 0);
    if (created < 0) throw new IllegalStateException("softBodyCreate: " + abiLastErrorCode());
    int rope = (int) created;                     // ⟦基于 id 的调用使用 int|the id-based calls take an int⟧

    for (int i = 0; i < NODES; i++) {
        double x = SPAN * i / (NODES - 1);
        boolean pin = i == 0 || i == NODES - 1;   // ⟦两端都是锚点|both ends are anchors⟧
        long p = softBodyAddParticle(world, rope, x, DECK_Y, 0, LINK_MASS, pin ? 1 : 0);
        if (p < 0) throw new IllegalStateException("addParticle: " + abiLastErrorCode());
    }
    return rope;
}"##;

const RP_S2_SOLVER: &str = r##"// ⟦距离约束属于 XPBD 路径：模式 0 = MassSpring，1 = XPBD。|Distance constraints belong to the XPBD path: mode 0 = MassSpring, 1 = XPBD.⟧
// ⟦iterations 是每步的投影次数，必须大于零；|iterations is the projection count per step and must be greater than zero;⟧
// ⟦compliance 是物体默认值，必须有限且大于等于零。|compliance is the body default and must be finite and zero or more.⟧
if (!softBodyConfigureSolver(world, rope, 1, 12, 0.0))
    throw new IllegalStateException("configureSolver: " + abiLastErrorCode());

// ⟦求解在 world_step 内运行，一次覆盖所有软体。|The solve runs inside world_step and covers every soft body at once.⟧
for (int frame = 0; frame < 240; frame++) {
    worldStep(world, 1.0 / 60.0);                 // ⟦dt 在 (0, 1] 内|dt in (0, 1]⟧
    if (abiLastErrorCode() != 0)
        throw new IllegalStateException("step " + frame + ": " + abiLastErrorCode());
}"##;

const RP_S3_EDGES: &str = r##"// ⟦每段一个距离约束。静止长度取添加时的间距，|One distance constraint per segment. The rest length is the spacing at add⟧
// ⟦因此直线布局就是直线静止形状。|time, so a straight layout is a straight rest shape.⟧
for (int i = 0; i + 1 < NODES; i++)
    if (!softBodyAddDistanceConstraint(world, rope, i, i + 1, 1.0e-5))
        throw new IllegalStateException("segment " + i + ": " + abiLastErrorCode());

// ⟦弯曲：对每个三元组的外侧粒子添加一条边，先按硬约束添加，然后|Bending: an edge over the outer particles of each triple, added hard and then⟧
// ⟦通过其插入索引软化。段边先加入，所以第一条|softened through its insertion index. Segment edges come first, so the first⟧
// ⟦弯曲边位于 NODES 减 1 的位置。|bending edge is at NODES minus 1.⟧
for (int i = 0; i + 2 < NODES; i++) {
    if (!softBodyAddBending(world, rope, i, i + 2))
        throw new IllegalStateException("bend " + i + ": " + abiLastErrorCode());
    if (!softBodySetDistanceConstraintCompliance(world, rope, (NODES - 1) + i, 1.0e-4))
        throw new IllegalStateException("bend compliance " + i + ": " + abiLastErrorCode());
}"##;

const RP_S4_LOAD: &str = r##"// ⟦载荷是一个节点上的质量：质量在创建粒子时固定，且|The load is mass at one node: mass is fixed at particle creation, and a⟧
// ⟦被固定的粒子会忽略质量，因此要在添加节点时选择质量。|pinned particle ignores it, so pick the mass when the node is added.⟧
private static final int    LOAD_NODE = NODES / 2;
private static final double LOAD_MASS = 20.0;

double mass = (i == LOAD_NODE) ? LOAD_MASS : LINK_MASS;
long p = softBodyAddParticle(world, rope, x, DECK_Y, 0, mass, pin ? 1 : 0);

// ⟦... 在边存在且物体已经步进之后：|... after the edges exist and the body has been stepped:⟧
try (Arena arena = Arena.ofConfined()) {
    int n = softBodyReadParticles(world, rope, 0L, 0L, 0);   // ⟦探测：只返回总数|probe: total only⟧
    MemorySegment pos = arena.allocate(24L * n, 8);          // ⟦Vec3 = 3 x f64|Vec3 = 3 x f64⟧
    MemorySegment inv = arena.allocate(8L * n, 8);           // ⟦0.0 = 已固定|0.0 = pinned⟧
    if (softBodyReadParticles(world, rope, pos.address(), inv.address(), n) != n)
        throw new IllegalStateException("readParticles: " + abiLastErrorCode());

    double lowest = Double.POSITIVE_INFINITY;
    for (int k = 0; k < n; k++)
        lowest = Math.min(lowest, pos.get(ValueLayout.JAVA_DOUBLE, 24L * k + 8));
    double sag = DECK_Y - lowest;                            // ⟦两个固定点都位于 DECK_Y|both pins sit at DECK_Y⟧

    int edges = softBodyReadStress(world, rope, 0L, 0);      // ⟦边的总数，不写入任何内容|total edges, nothing written⟧
    MemorySegment strain = arena.allocate(8L * edges, 8);    // ⟦每条边一个 f64|one f64 per edge⟧
    if (softBodyReadStress(world, rope, strain.address(), edges) != edges)
        throw new IllegalStateException("readStress: " + abiLastErrorCode());

    double peak = 0.0;
    for (int e = 0; e < edges; e++)
        peak = Math.max(peak, strain.get(ValueLayout.JAVA_DOUBLE, 8L * e));
    System.out.printf("sag %.3f m, peak strain %.5f%n", sag, peak);
}"##;

const RP_S5_SELF: &str = r##"// ⟦每个自由粒子变成该半径的球。距离小于两倍|Every free particle becomes a sphere of this radius. Pairs closer than twice⟧
// ⟦半径的粒子对会分离，但已经被距离约束连接的粒子对除外。|the radius separate, except a pair already joined by a distance constraint.⟧
if (!softBodySetSelfCollision(world, rope, 0.2, 0.0))
    throw new IllegalStateException("selfCollision: " + abiLastErrorCode());

// ⟦摩擦力跟随自碰撞；mu 的范围是 0 到 1。|Friction follows self-collision; mu ranges from 0 to 1.⟧
if (!softBodySetSelfCollisionFriction(world, rope, 0.4))
    throw new IllegalStateException("selfCollisionFriction: " + abiLastErrorCode());

// ⟦盘绕是需要它的场景；绷紧的跨距不需要，一次调用即可清除。|Coiling is the case that needs it; a taut span does not, and one call clears it.⟧
if (!softBodyClearSelfCollision(world, rope))
    throw new IllegalStateException("clearSelfCollision: " + abiLastErrorCode());"##;

const RP_S6_BRIDGE: &str = r##"// ⟦RopeBridge.java——两条下垂的缆索、八块木板，以及驱动可行走桥面的|RopeBridge.java — two sagging cables, eight planks, and a read-back that⟧
// ⟦回读。|drives the walkable deck.⟧
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class RopeBridge {
    private static final int    NODES = 17;           // ⟦16 段，间距 0.5 m|16 segments, 0.5 m apart⟧
    private static final double SPAN = 8.0;
    private static final double DECK_Y = 3.0;
    private static final double SAG = 0.5;            // ⟦写入静止形状|laid into the rest shape⟧
    private static final double HALF_WIDTH = 1.0;     // ⟦桥面宽 2 m|the deck is 2 m wide⟧
    private static final double LINK_MASS = 0.5;
    private static final double DECK_MASS = 2.0;      // ⟦每个节点承担的桥面重量|deck weight carried per node⟧
    private static final double STRETCH = 1.0e-5;     // ⟦段柔度|segment compliance⟧
    private static final double BENDING = 1.0e-4;     // ⟦比段更软|softer than the segments⟧
    private static final int    PLANKS = 8;
    private static final double PLANK_HALF_X = 0.4;   // ⟦木板中心间距 1.0 m|1.0 m between plank centres⟧
    private static final double PLANK_HALF_Y = 0.05;

    public static void main(String[] args) {
        System.load(args[0]);                         // ⟦libmps.so / mps.dll / libmps.dylib|libmps.so / mps.dll / libmps.dylib⟧
        long world = worldCreate(0, -9.81, 0);
        int cableA = buildRope(world, -HALF_WIDTH);
        int cableB = buildRope(world, +HALF_WIDTH);
        long[] planks = buildPlanks(world);

        try (Arena arena = Arena.ofConfined()) {
            int n = softBodyReadParticles(world, cableA, 0L, 0L, 0);
            MemorySegment posA = arena.allocate(24L * n, 8);
            MemorySegment posB = arena.allocate(24L * n, 8);

            for (int frame = 0; frame < 300; frame++) {
                worldStep(world, 1.0 / 60.0);
                if (abiLastErrorCode() != 0)
                    throw new IllegalStateException("step " + frame + ": " + abiLastErrorCode());
                softBodyReadParticles(world, cableA, posA.address(), 0L, n);
                softBodyReadParticles(world, cableB, posB.address(), 0L, n);
                updatePlanks(world, planks, posA, posB);
            }
            report(world, cableA, posA, n, arena);
        } finally {
            worldDestroy(world);
        }
    }

    private static int buildRope(long world, double z) {
        long created = softBodyCreate(world, 0, -9.81, 0);
        if (created < 0) throw new IllegalStateException("softBodyCreate: " + abiLastErrorCode());
        int rope = (int) created;

        if (!softBodyConfigureSolver(world, rope, 1, 12, 0.0))
            throw new IllegalStateException("configureSolver: " + abiLastErrorCode());

        // ⟦先将下垂量写入粒子：每条边的静止长度取|Lay the sag into the particles first: every edge takes its rest length⟧
        // ⟦其添加时的间距，因此静止形状已经是一条曲线。|from the spacing it is added in, so the rest shape is already a curve.⟧
        for (int i = 0; i < NODES; i++) {
            double t = (double) i / (NODES - 1);
            double x = SPAN * t;
            double y = DECK_Y - SAG * 4.0 * t * (1.0 - t);
            boolean pin = i == 0 || i == NODES - 1;
            double mass = pin ? LINK_MASS : DECK_MASS;
            long p = softBodyAddParticle(world, rope, x, y, z, mass, pin ? 1 : 0);
            if (p < 0) throw new IllegalStateException("addParticle: " + abiLastErrorCode());
        }

        for (int i = 0; i + 1 < NODES; i++)
            if (!softBodyAddDistanceConstraint(world, rope, i, i + 1, STRETCH))
                throw new IllegalStateException("segment " + i + ": " + abiLastErrorCode());

        for (int i = 0; i + 2 < NODES; i++) {
            if (!softBodyAddBending(world, rope, i, i + 2))
                throw new IllegalStateException("bend " + i + ": " + abiLastErrorCode());
            if (!softBodySetDistanceConstraintCompliance(world, rope, (NODES - 1) + i, BENDING))
                throw new IllegalStateException("bend compliance " + i + ": " + abiLastErrorCode());
        }
        return rope;
    }

    private static long[] buildPlanks(long world) {
        long[] planks = new long[PLANKS];
        for (int k = 0; k < PLANKS; k++) {
            int i = 1 + 2 * k;                        // ⟦每两个节点一块木板|one plank every two nodes⟧
            double t = (double) i / (NODES - 1);
            double x = SPAN * t;
            double y = DECK_Y - SAG * 4.0 * t * (1.0 - t);

            long builder = rigidBodyBuilderCreate(2);            // ⟦运动学，基于位置|kinematic, position based⟧
            if (builder == 0) throw new IllegalStateException("body builder: " + abiLastErrorCode());
            rigidBodyBuilderSetTranslation(builder, x, y, 0);
            long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
            if (body == 0) throw new IllegalStateException("insert body: " + abiLastErrorCode());

            long collider = colliderBuilderCreateObb(0, 0, 0,
                    PLANK_HALF_X, PLANK_HALF_Y, HALF_WIDTH + 0.1,
                    0, 0, 0, 1);
            if (collider == 0) throw new IllegalStateException("collider: " + abiLastErrorCode());
            worldInsertColliderWithParent(world, colliderBuilderBuild(collider), body);
            planks[k] = body;
        }
        return planks;
    }

    private static void updatePlanks(long world, long[] planks,
                                     MemorySegment posA, MemorySegment posB) {
        for (int k = 0; k < planks.length; k++) {
            int i = 1 + 2 * k;
            double x = 0.5 * (posA.get(ValueLayout.JAVA_DOUBLE, 24L * i)
                    + posB.get(ValueLayout.JAVA_DOUBLE, 24L * i));
            double y = 0.5 * (posA.get(ValueLayout.JAVA_DOUBLE, 24L * i + 8)
                    + posB.get(ValueLayout.JAVA_DOUBLE, 24L * i + 8));
            double z = 0.5 * (posA.get(ValueLayout.JAVA_DOUBLE, 24L * i + 16)
                    + posB.get(ValueLayout.JAVA_DOUBLE, 24L * i + 16));

            // ⟦桥面跟随所悬挂缆索的斜率。|The deck follows the slope of the cable it hangs from.⟧
            double dx = posA.get(ValueLayout.JAVA_DOUBLE, 24L * (i + 1))
                    - posA.get(ValueLayout.JAVA_DOUBLE, 24L * (i - 1));
            double dy = posA.get(ValueLayout.JAVA_DOUBLE, 24L * (i + 1) + 8)
                    - posA.get(ValueLayout.JAVA_DOUBLE, 24L * (i - 1) + 8);
            double pitch = Math.atan2(dy, dx);
            double qz = Math.sin(0.5 * pitch);
            double qw = Math.cos(0.5 * pitch);
            if (!rigidBodySetPose(world, planks[k], x, y, z, 0, 0, qz, qw, 1))
                throw new IllegalStateException("plank " + k + ": " + abiLastErrorCode());
        }
    }

    private static void report(long world, int cable, MemorySegment pos, int n, Arena arena) {
        double lowest = Double.POSITIVE_INFINITY;
        for (int i = 0; i < n; i++)
            lowest = Math.min(lowest, pos.get(ValueLayout.JAVA_DOUBLE, 24L * i + 8));

        int edges = softBodyReadStress(world, cable, 0L, 0);
        MemorySegment strain = arena.allocate(8L * edges, 8);
        if (softBodyReadStress(world, cable, strain.address(), edges) != edges)
            throw new IllegalStateException("readStress: " + abiLastErrorCode());
        int peakEdge = -1;
        double peak = 0.0;
        for (int e = 0; e < edges; e++) {
            double s = strain.get(ValueLayout.JAVA_DOUBLE, 8L * e);
            if (s > peak) {
                peak = s;
                peakEdge = e;
            }
        }
        System.out.printf("sag %.3f m, peak strain %.5f on edge %d%n",
                DECK_Y - lowest, peak, peakEdge);
    }
}"##;

const RP_S6_BRIDGE_C: &str = r##"/* ⟦完整场景，C 接口：两条下垂缆索、八块木板，以及驱动可行走桥面的|Complete scene, C surface: two sagging cables, eight planks, and a read-back⟧
   ⟦回读。|that drives the walkable deck.⟧
   ⟦构建：cc bridge.c -I crates/mps-core/include -L target/release -lmps -lm|build: cc bridge.c -I crates/mps-core/include -L target/release -lmps -lm⟧ */
#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "rigid_body.h"

#define NODES 17
#define PLANKS 8

static const double SPAN = 8.0;
static const double DECK_Y = 3.0;
static const double SAG = 0.5;             /* ⟦写入静止形状|laid into the rest shape⟧ */
static const double HALF_WIDTH = 1.0;      /* ⟦桥面宽 2 m|the deck is 2 m wide⟧ */
static const double LINK_MASS = 0.5;
static const double DECK_MASS = 2.0;       /* ⟦每个节点承担的桥面重量|deck weight carried per node⟧ */
static const double STRETCH = 1.0e-5;      /* ⟦段柔度|segment compliance⟧ */
static const double BENDING = 1.0e-4;      /* ⟦比段更软|softer than the segments⟧ */
static const double PLANK_HALF_X = 0.4;    /* ⟦木板中心间距 1.0 m|1.0 m between plank centres⟧ */
static const double PLANK_HALF_Y = 0.05;

static int failed(const char *what) {
    fprintf(stderr, "%s: %s\n", what, last_error_message());
    return 0;
}

static int build_rope(struct WorldHandle *world, double z, uint32_t *out) {
    uint32_t rope = soft_body_create(world, (struct Vec3){ 0.0, -9.81, 0.0 });
    if (rope == UINT32_MAX) return failed("soft_body_create");
    if (!soft_body_configure_solver(world, rope, 1, 12, 0.0)._0) return failed("solver");

    /* ⟦先将下垂量写入粒子：每条边的静止长度取|Lay the sag into the particles first: every edge takes its rest length⟧
       ⟦其添加时的间距，因此静止形状已经是一条曲线。|from the spacing it is added in, so the rest shape is already a curve.⟧ */
    for (uint32_t i = 0; i < NODES; i++) {
        double t = (double) i / (NODES - 1);
        double x = SPAN * t;
        double y = DECK_Y - SAG * 4.0 * t * (1.0 - t);
        int pin = i == 0 || i == NODES - 1;
        double mass = pin ? LINK_MASS : DECK_MASS;
        if (soft_body_add_particle(world, rope, x, y, z, mass,
                                   pin ? Bool_TRUE : Bool_FALSE) == UINT32_MAX)
            return failed("add_particle");
    }

    for (uint32_t i = 0; i + 1 < NODES; i++)
        if (!soft_body_add_distance_constraint(world, rope, i, i + 1, STRETCH)._0)
            return failed("segment");

    /* ⟦每两个节点一条弯曲边，每条都比段更软。|One bend edge every two nodes, each softer than the segments.⟧ */
    for (uint32_t i = 0; i + 2 < NODES; i++) {
        if (!soft_body_add_bending(world, rope, i, i + 2)._0) return failed("bend");
        if (!soft_body_set_distance_constraint_compliance(
                world, rope, (NODES - 1) + i, BENDING)._0)
            return failed("bend compliance");
    }

    *out = rope;
    return 1;
}

static int build_planks(struct WorldHandle *world, RigidBodyHandleRaw planks[PLANKS]) {
    for (int k = 0; k < PLANKS; k++) {
        int i = 1 + 2 * k;                        /* ⟦每两个节点一块木板|one plank every two nodes⟧ */
        double t = (double) i / (NODES - 1);
        double x = SPAN * t;
        double y = DECK_Y - SAG * 4.0 * t * (1.0 - t);

        struct RigidBodyBuilderHandle *builder =
            rigid_body_builder_create(BodyStatus_KinematicPositionBased);
        if (builder == NULL) return failed("body builder");
        rigid_body_builder_set_translation(builder, (struct Vec3){ x, y, 0.0 });
        RigidBodyHandleRaw body =
            world_insert_rigid_body(world, rigid_body_builder_build(builder));
        if (body == 0) return failed("insert body");

        struct ColliderBuilderHandle *collider = collider_builder_create_obb((struct Obb){
            { 0.0, 0.0, 0.0 },
            { PLANK_HALF_X, PLANK_HALF_Y, HALF_WIDTH + 0.1 },
            { 0.0, 0.0, 0.0, 1.0 } });
        if (collider == NULL) return failed("collider");
        if (world_insert_collider_with_parent(world,
                collider_builder_build(collider), body) == 0)
            return failed("insert collider");
        planks[k] = body;
    }
    return 1;
}

static int update_planks(struct WorldHandle *world, const RigidBodyHandleRaw planks[PLANKS],
                         const struct Vec3 *pos_a, const struct Vec3 *pos_b) {
    for (int k = 0; k < PLANKS; k++) {
        int i = 1 + 2 * k;
        double x = 0.5 * (pos_a[i].x + pos_b[i].x);
        double y = 0.5 * (pos_a[i].y + pos_b[i].y);
        double z = 0.5 * (pos_a[i].z + pos_b[i].z);

        /* ⟦桥面跟随所悬挂缆索的斜率。|The deck follows the slope of the cable it hangs from.⟧ */
        double pitch = atan2(pos_a[i + 1].y - pos_a[i - 1].y,
                             pos_a[i + 1].x - pos_a[i - 1].x);
        double qz = sin(0.5 * pitch);
        double qw = cos(0.5 * pitch);
        if (!rigid_body_set_pose(world, planks[k], (struct Vec3){ x, y, z },
                                 (struct Quat){ 0.0, 0.0, qz, qw }, Bool_TRUE)._0)
            return failed("plank pose");
    }
    return 1;
}

int main(void) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    if (world == NULL) {
        failed("world");
        return 1;
    }

    uint32_t cable_a = 0, cable_b = 0;
    RigidBodyHandleRaw planks[PLANKS];
    if (!build_rope(world, -HALF_WIDTH, &cable_a) ||
        !build_rope(world, HALF_WIDTH, &cable_b) ||
        !build_planks(world, planks)) {
        world_destroy(world);
        return 1;
    }

    struct Vec3 pos_a[NODES], pos_b[NODES];
    for (int frame = 0; frame < 300; frame++) {
        world_step(world, 1.0 / 60.0);
        if (last_error_code() != ERR_OK) {
            failed("step");
            world_destroy(world);
            return 1;
        }
        if (soft_body_read_particles(world, cable_a, pos_a, NULL, NODES) != NODES ||
            soft_body_read_particles(world, cable_b, pos_b, NULL, NODES) != NODES) {
            failed("read_particles");
            world_destroy(world);
            return 1;
        }
        if (!update_planks(world, planks, pos_a, pos_b)) {
            world_destroy(world);
            return 1;
        }
    }

    /* ⟦从最低节点计算下垂量，然后求整条缆索的最大边应变。|Sag from the lowest node, then the worst edge strain of the whole cable.⟧ */
    double lowest = pos_a[0].y;
    for (int i = 1; i < NODES; i++)
        if (pos_a[i].y < lowest) lowest = pos_a[i].y;

    uint32_t edges = soft_body_read_stress(world, cable_a, NULL, 0);
    double strain[2 * NODES];
    if (edges > 2 * NODES) {
        fprintf(stderr, "stress: %u edges do not fit the buffer\n", edges);
        world_destroy(world);
        return 1;
    }
    if (soft_body_read_stress(world, cable_a, strain, edges) != edges) {
        failed("read_stress");
        world_destroy(world);
        return 1;
    }
    int peak_edge = -1;
    double peak = 0.0;
    for (uint32_t e = 0; e < edges; e++)
        if (strain[e] > peak) {
            peak = strain[e];
            peak_edge = (int) e;
        }
    printf("sag %.3f m, peak strain %.5f on edge %d\n",
           DECK_Y - lowest, peak, peak_edge);

    world_destroy(world);
    return 0;
}"##;

const RP_S6_BRIDGE_RUST: &str = r##"// ⟦来自 Rust 宿主的同一座桥：两条缆索、跟随它们的运动学木板，|The same bridge from a Rust host: the two cables, the kinematic planks that⟧
// ⟦以及下垂/应变报告。|follow them, and the sag/strain report.⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct Bool {
    _0: u8,
}

const BOOL_TRUE: Bool = Bool { _0: 1 };
const BOOL_FALSE: Bool = Bool { _0: 0 };

#[repr(C)]
#[derive(Clone, Copy)]
struct Vec3 {
    x: f64,
    y: f64,
    z: f64,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct Quat {
    i: f64,
    j: f64,
    k: f64,
    w: f64,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct Obb {
    center: Vec3,
    half_extents: Vec3,
    rotation: Quat,
}

struct WorldHandle {
    _private: [u8; 0],
}
struct RigidBodyBuilderHandle {
    _private: [u8; 0],
}
struct RigidBodyMemHandle {
    _private: [u8; 0],
}
struct ColliderBuilderHandle {
    _private: [u8; 0],
}
struct ColliderMemHandle {
    _private: [u8; 0],
}

const NODES: usize = 17;
const PLANKS: usize = 8;
const SPAN: f64 = 8.0;
const DECK_Y: f64 = 3.0;
const SAG: f64 = 0.5;              // ⟦写入静止形状|laid into the rest shape⟧
const HALF_WIDTH: f64 = 1.0;       // ⟦桥面宽 2 m|the deck is 2 m wide⟧
const LINK_MASS: f64 = 0.5;
const DECK_MASS: f64 = 2.0;        // ⟦每个节点承担的桥面重量|deck weight carried per node⟧
const STRETCH: f64 = 1.0e-5;       // ⟦段柔度|segment compliance⟧
const BENDING: f64 = 1.0e-4;       // ⟦比段更软|softer than the segments⟧
const PLANK_HALF_X: f64 = 0.4;
const PLANK_HALF_Y: f64 = 0.05;
const KINEMATIC: u32 = 2;          // ⟦BodyStatus_KinematicPositionBased|BodyStatus_KinematicPositionBased⟧

unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn world_step(world: *mut WorldHandle, delta_seconds: f64);
    fn last_error_code() -> u32;
    fn last_error_message() -> *const core::ffi::c_char;

    fn soft_body_create(world: *mut WorldHandle, gravity: Vec3) -> u32;
    fn soft_body_configure_solver(world: *mut WorldHandle, id: u32, solver_mode: u32,
                                  iterations: u32, compliance: f64) -> Bool;
    fn soft_body_add_particle(world: *mut WorldHandle, id: u32, x: f64, y: f64, z: f64,
                              mass: f64, pinned: Bool) -> u32;
    fn soft_body_add_distance_constraint(world: *mut WorldHandle, id: u32, a: u32, b: u32,
                                         compliance: f64) -> Bool;
    fn soft_body_add_bending(world: *mut WorldHandle, id: u32, p: u32, q: u32) -> Bool;
    fn soft_body_set_distance_constraint_compliance(world: *mut WorldHandle, id: u32,
                                                    index: u32, compliance: f64) -> Bool;
    fn soft_body_read_particles(world: *const WorldHandle, id: u32, out_pos: *mut Vec3,
                                out_inv_mass: *mut f64, capacity: u32) -> u32;
    fn soft_body_read_stress(world: *const WorldHandle, id: u32,
                             out_strain: *mut f64, capacity: u32) -> u32;

    fn rigid_body_builder_create(status: u32) -> *mut RigidBodyBuilderHandle;
    fn rigid_body_builder_set_translation(builder: *mut RigidBodyBuilderHandle,
                                          translation: Vec3);
    fn rigid_body_builder_build(builder: *mut RigidBodyBuilderHandle) -> *mut RigidBodyMemHandle;
    fn world_insert_rigid_body(world: *mut WorldHandle, built: *mut RigidBodyMemHandle) -> u64;
    fn collider_builder_create_obb(obb: Obb) -> *mut ColliderBuilderHandle;
    fn collider_builder_build(builder: *mut ColliderBuilderHandle) -> *mut ColliderMemHandle;
    fn world_insert_collider_with_parent(world: *mut WorldHandle,
                                         memory_handle: *mut ColliderMemHandle,
                                         parent: u64) -> u64;
    fn rigid_body_set_pose(world: *mut WorldHandle, handle: u64, translation: Vec3,
                           rotation: Quat, wake_up: Bool) -> Bool;
}

fn last_error() -> String {
    unsafe {
        let text = last_error_message();
        if text.is_null() {
            return String::from("no message");
        }
        core::ffi::CStr::from_ptr(text).to_string_lossy().into_owned()
    }
}

unsafe fn build_rope(world: *mut WorldHandle, z: f64) -> Option<u32> {
    let rope = soft_body_create(world, Vec3 { x: 0.0, y: -9.81, z: 0.0 });
    if rope == u32::MAX {
        eprintln!("soft_body_create: {}", last_error());
        return None;
    }
    if soft_body_configure_solver(world, rope, 1, 12, 0.0)._0 == 0 {
        eprintln!("solver: {}", last_error());
        return None;
    }

    // ⟦先将下垂量写入粒子：每条边的静止长度取|Lay the sag into the particles first: every edge takes its rest length⟧
    // ⟦其添加时的间距，因此静止形状已经是一条曲线。|from the spacing it is added in, so the rest shape is already a curve.⟧
    for i in 0..NODES {
        let t = i as f64 / (NODES - 1) as f64;
        let x = SPAN * t;
        let y = DECK_Y - SAG * 4.0 * t * (1.0 - t);
        let pin = i == 0 || i == NODES - 1;
        let mass = if pin { LINK_MASS } else { DECK_MASS };
        let particle = soft_body_add_particle(
            world, rope, x, y, z, mass,
            if pin { BOOL_TRUE } else { BOOL_FALSE },
        );
        if particle == u32::MAX {
            eprintln!("add_particle: {}", last_error());
            return None;
        }
    }

    for i in 0..NODES - 1 {
        if soft_body_add_distance_constraint(world, rope, i as u32, i as u32 + 1,
                                             STRETCH)._0 == 0
        {
            eprintln!("segment {}: {}", i, last_error());
            return None;
        }
    }

    // ⟦每两个节点一条弯曲边，每条都比段更软。|One bend edge every two nodes, each softer than the segments.⟧
    for i in 0..NODES - 2 {
        if soft_body_add_bending(world, rope, i as u32, i as u32 + 2)._0 == 0 {
            eprintln!("bend {}: {}", i, last_error());
            return None;
        }
        if soft_body_set_distance_constraint_compliance(
            world, rope, (NODES - 1 + i) as u32, BENDING)._0 == 0
        {
            eprintln!("bend compliance {}: {}", i, last_error());
            return None;
        }
    }

    Some(rope)
}

unsafe fn build_planks(world: *mut WorldHandle) -> Option<[u64; PLANKS]> {
    let mut planks = [0u64; PLANKS];
    for k in 0..PLANKS {
        let i = 1 + 2 * k;                        // ⟦每两个节点一块木板|one plank every two nodes⟧
        let t = i as f64 / (NODES - 1) as f64;
        let x = SPAN * t;
        let y = DECK_Y - SAG * 4.0 * t * (1.0 - t);

        let builder = rigid_body_builder_create(KINEMATIC);
        if builder.is_null() {
            eprintln!("body builder: {}", last_error());
            return None;
        }
        rigid_body_builder_set_translation(builder, Vec3 { x, y, z: 0.0 });
        let body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
        if body == 0 {
            eprintln!("insert body: {}", last_error());
            return None;
        }

        let collider = collider_builder_create_obb(Obb {
            center: Vec3 { x: 0.0, y: 0.0, z: 0.0 },
            half_extents: Vec3 { x: PLANK_HALF_X, y: PLANK_HALF_Y, z: HALF_WIDTH + 0.1 },
            rotation: Quat { i: 0.0, j: 0.0, k: 0.0, w: 1.0 },
        });
        if collider.is_null() {
            eprintln!("collider: {}", last_error());
            return None;
        }
        if world_insert_collider_with_parent(world, collider_builder_build(collider), body) == 0 {
            eprintln!("insert collider: {}", last_error());
            return None;
        }
        planks[k] = body;
    }
    Some(planks)
}

unsafe fn update_planks(world: *mut WorldHandle, planks: &[u64; PLANKS],
                        pos_a: &[Vec3], pos_b: &[Vec3]) -> bool {
    for k in 0..PLANKS {
        let i = 1 + 2 * k;
        let x = 0.5 * (pos_a[i].x + pos_b[i].x);
        let y = 0.5 * (pos_a[i].y + pos_b[i].y);
        let z = 0.5 * (pos_a[i].z + pos_b[i].z);

        // ⟦桥面跟随所悬挂缆索的斜率。|The deck follows the slope of the cable it hangs from.⟧
        let pitch = (pos_a[i + 1].y - pos_a[i - 1].y).atan2(pos_a[i + 1].x - pos_a[i - 1].x);
        let half = 0.5 * pitch;
        let pose = rigid_body_set_pose(
            world,
            planks[k],
            Vec3 { x, y, z },
            Quat { i: 0.0, j: 0.0, k: half.sin(), w: half.cos() },
            BOOL_TRUE,
        );
        if pose._0 == 0 {
            eprintln!("plank {}: {}", k, last_error());
            return false;
        }
    }
    true
}

fn main() {
    unsafe {
        let world = world_create(Vec3 { x: 0.0, y: -9.81, z: 0.0 });
        if world.is_null() {
            eprintln!("world: {}", last_error());
            return;
        }

        let (cable_a, cable_b, planks) = match (
            build_rope(world, -HALF_WIDTH),
            build_rope(world, HALF_WIDTH),
            build_planks(world),
        ) {
            (Some(a), Some(b), Some(p)) => (a, b, p),
            _ => {
                world_destroy(world);
                return;
            }
        };

        let mut pos_a = vec![Vec3 { x: 0.0, y: 0.0, z: 0.0 }; NODES];
        let mut pos_b = vec![Vec3 { x: 0.0, y: 0.0, z: 0.0 }; NODES];
        for frame in 0..300 {
            world_step(world, 1.0 / 60.0);
            if last_error_code() != 0 {
                eprintln!("step {}: {}", frame, last_error());
                world_destroy(world);
                return;
            }
            let read_a = soft_body_read_particles(world, cable_a, pos_a.as_mut_ptr(),
                                                  core::ptr::null_mut(), NODES as u32);
            let read_b = soft_body_read_particles(world, cable_b, pos_b.as_mut_ptr(),
                                                  core::ptr::null_mut(), NODES as u32);
            if read_a as usize != NODES || read_b as usize != NODES {
                eprintln!("read_particles: {}", last_error());
                world_destroy(world);
                return;
            }
            if !update_planks(world, &planks, &pos_a, &pos_b) {
                world_destroy(world);
                return;
            }
        }

        // ⟦从最低节点计算下垂量，然后求整条缆索的最大边应变。|Sag from the lowest node, then the worst edge strain of the whole cable.⟧
        let mut lowest = pos_a[0].y;
        for node in &pos_a[1..] {
            if node.y < lowest {
                lowest = node.y;
            }
        }

        let edges = soft_body_read_stress(world, cable_a, core::ptr::null_mut(), 0);
        let mut strain = vec![0.0f64; edges as usize];
        if soft_body_read_stress(world, cable_a, strain.as_mut_ptr(), edges) != edges {
            eprintln!("read_stress: {}", last_error());
            world_destroy(world);
            return;
        }
        let mut peak = 0.0f64;
        let mut peak_edge = -1i32;
        for (e, value) in strain.iter().enumerate() {
            if *value > peak {
                peak = *value;
                peak_edge = e as i32;
            }
        }
        println!("sag {:.3} m, peak strain {:.5} on edge {}",
                 DECK_Y - lowest, peak, peak_edge);

        world_destroy(world);
    }
}
// ⟦构建：cargo build --release -p mps-jni|build: cargo build --release -p mps-jni⟧
//        ⟦rustc bridge.rs --edition 2024 -L target/release -lmps                    (Linux, macOS)|rustc bridge.rs --edition 2024 -L target/release -lmps                    (Linux, macOS)⟧
//        ⟦rustc bridge.rs --edition 2024 -L target/release -C link-arg=mps.dll.lib  (Windows)|rustc bridge.rs --edition 2024 -L target/release -C link-arg=mps.dll.lib  (Windows)⟧"##;

const RP_S6_BRIDGE_FFM: &str = r##"// ⟦RopeBridgeFfm.java——通过 C 符号实现的同一座桥：Linker、SymbolLookup|RopeBridgeFfm.java — the same bridge through C symbols: Linker, SymbolLookup⟧
// ⟦以及手写的 Vec3/Quat/Obb 布局；abi_supports_ffm 来自探测库。|and the hand-written Vec3/Quat/Obb layouts; abi_supports_ffm comes from the probe.⟧
package org.polaris2023.mps;

import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

public final class RopeBridgeFfm {
    private static final int    NODES = 17;           // ⟦16 段，间距 0.5 m|16 segments, 0.5 m apart⟧
    private static final double SPAN = 8.0;
    private static final double DECK_Y = 3.0;
    private static final double SAG = 0.5;            // ⟦写入静止形状|laid into the rest shape⟧
    private static final double HALF_WIDTH = 1.0;     // ⟦桥面宽 2 m|the deck is 2 m wide⟧
    private static final double LINK_MASS = 0.5;
    private static final double DECK_MASS = 2.0;      // ⟦每个节点承担的桥面重量|deck weight carried per node⟧
    private static final double STRETCH = 1.0e-5;     // ⟦段柔度|segment compliance⟧
    private static final double BENDING = 1.0e-4;     // ⟦比段更软|softer than the segments⟧
    private static final int    PLANKS = 8;
    private static final double PLANK_HALF_X = 0.4;   // ⟦木板中心间距 1.0 m|1.0 m between plank centres⟧
    private static final double PLANK_HALF_Y = 0.05;

    private static final MemoryLayout VEC3 = MemoryLayout.structLayout(
            C_DOUBLE.withName("x"), C_DOUBLE.withName("y"), C_DOUBLE.withName("z"));
    private static final MemoryLayout QUAT = MemoryLayout.structLayout(
            C_DOUBLE.withName("i"), C_DOUBLE.withName("j"),
            C_DOUBLE.withName("k"), C_DOUBLE.withName("w"));
    private static final MemoryLayout OBB = MemoryLayout.structLayout(
            VEC3.withName("center"), VEC3.withName("half_extents"), QUAT.withName("rotation"));
    private static final MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);  // ⟦struct Bool|struct Bool⟧

    private static final Linker LINKER = Linker.nativeLinker();

    private static MethodHandle fn(SymbolLookup lib, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(), fd);
    }

    private static boolean ok(MemorySegment group) {
        return group.get(JAVA_BYTE, 0L) != 0;
    }

    private static MemorySegment vec(Arena arena, double x, double y, double z) {
        MemorySegment v = arena.allocate(VEC3);
        v.set(C_DOUBLE, 0L, x);
        v.set(C_DOUBLE, 8L, y);
        v.set(C_DOUBLE, 16L, z);
        return v;
    }

    private static MemorySegment quat(Arena arena, double i, double j, double k, double w) {
        MemorySegment q = arena.allocate(QUAT);
        q.set(C_DOUBLE, 0L, i);
        q.set(C_DOUBLE, 8L, j);
        q.set(C_DOUBLE, 16L, k);
        q.set(C_DOUBLE, 24L, w);
        return q;
    }

    public static void main(String[] args) throws Throwable {
        // ⟦args[0] = mps_ffm 探测 cdylib，args[1] = 世界 cdylib（libmps / mps.dll）。|args[0] = mps_ffm probe cdylib, args[1] = world cdylib (libmps / mps.dll).⟧
        try (Arena arena = Arena.ofConfined()) {
            SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(args[0]), arena);
            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(args[1]), arena);

            MethodHandle supportsFfm = fn(probe, "abi_supports_ffm", FunctionDescriptor.of(BOOL));
            if (!ok((MemorySegment) supportsFfm.invokeExact((SegmentAllocator) arena)))
                throw new IllegalStateException("cdylib reports no FFM surface");

            MethodHandle worldCreate = fn(lib, "world_create", FunctionDescriptor.of(ADDRESS, VEC3));
            MethodHandle worldStep = fn(lib, "world_step", FunctionDescriptor.ofVoid(ADDRESS, C_DOUBLE));
            MethodHandle worldDestroy = fn(lib, "world_destroy", FunctionDescriptor.ofVoid(ADDRESS));
            MethodHandle lastCode = fn(lib, "last_error_code", FunctionDescriptor.of(JAVA_INT));

            MethodHandle bodyCreate = fn(lib, "soft_body_create",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, VEC3));
            MethodHandle configure = fn(lib, "soft_body_configure_solver",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_INT, JAVA_INT, C_DOUBLE));
            MethodHandle addParticle = fn(lib, "soft_body_add_particle",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE, BOOL));
            MethodHandle addDistance = fn(lib, "soft_body_add_distance_constraint",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_INT, JAVA_INT, C_DOUBLE));
            MethodHandle addBending = fn(lib, "soft_body_add_bending",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_INT, JAVA_INT));
            MethodHandle setCompliance = fn(lib, "soft_body_set_distance_constraint_compliance",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_INT, C_DOUBLE));
            MethodHandle readParticles = fn(lib, "soft_body_read_particles",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, ADDRESS, ADDRESS, JAVA_INT));
            MethodHandle readStress = fn(lib, "soft_body_read_stress",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, ADDRESS, JAVA_INT));

            MethodHandle builderCreate = fn(lib, "rigid_body_builder_create",
                    FunctionDescriptor.of(ADDRESS, JAVA_INT));
            MethodHandle setTranslation = fn(lib, "rigid_body_builder_set_translation",
                    FunctionDescriptor.ofVoid(ADDRESS, VEC3));
            MethodHandle builderBuild = fn(lib, "rigid_body_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle insertBody = fn(lib, "world_insert_rigid_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle obbCreate = fn(lib, "collider_builder_create_obb",
                    FunctionDescriptor.of(ADDRESS, OBB));
            MethodHandle colliderBuild = fn(lib, "collider_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle insertCollider = fn(lib, "world_insert_collider_with_parent",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS, JAVA_LONG));
            MethodHandle setPose = fn(lib, "rigid_body_set_pose",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_LONG, VEC3, QUAT, BOOL));

            MemorySegment world = (MemorySegment) worldCreate.invokeExact(vec(arena, 0.0, -9.81, 0.0));
            try {
                MemorySegment free = arena.allocate(BOOL);
                free.set(JAVA_BYTE, 0L, (byte) 0);
                MemorySegment wake = arena.allocate(BOOL);
                wake.set(JAVA_BYTE, 0L, (byte) 1);

                int cableA = buildRope(arena, world, -HALF_WIDTH, free, lastCode,
                        bodyCreate, configure, addParticle, addDistance, addBending, setCompliance);
                int cableB = buildRope(arena, world, +HALF_WIDTH, free, lastCode,
                        bodyCreate, configure, addParticle, addDistance, addBending, setCompliance);
                long[] planks = buildPlanks(arena, world, lastCode, builderCreate, setTranslation,
                        builderBuild, insertBody, obbCreate, colliderBuild, insertCollider);

                int n = (int) readParticles.invokeExact(cableA,
                        MemorySegment.NULL, MemorySegment.NULL, 0);
                MemorySegment posA = arena.allocate(24L * n, 8);
                MemorySegment posB = arena.allocate(24L * n, 8);

                for (int frame = 0; frame < 300; frame++) {
                    worldStep.invokeExact(world, 1.0 / 60.0);
                    int code = (int) lastCode.invokeExact();
                    if (code != 0)
                        throw new IllegalStateException("step " + frame + ": " + code);
                    int a = (int) readParticles.invokeExact(world, cableA, posA, MemorySegment.NULL, n);
                    int b = (int) readParticles.invokeExact(world, cableB, posB, MemorySegment.NULL, n);
                    updatePlanks(arena, world, planks, posA, posB, setPose, wake, lastCode);
                }
                report(arena, world, cableA, posA, n, readStress, lastCode);
            } finally {
                worldDestroy.invokeExact(world);
            }
        }
    }

    private static int buildRope(Arena arena, MemorySegment world, double z,
                                 MemorySegment free, MethodHandle lastCode,
                                 MethodHandle bodyCreate, MethodHandle configure,
                                 MethodHandle addParticle, MethodHandle addDistance,
                                 MethodHandle addBending, MethodHandle setCompliance) throws Throwable {
        int rope = (int) bodyCreate.invokeExact(world, vec(arena, 0.0, -9.81, 0.0));
        if (rope < 0) throw new IllegalStateException("softBodyCreate: " + (int) lastCode.invokeExact());

        if (!ok((MemorySegment) configure.invokeExact(
                (SegmentAllocator) arena, world, rope, 1, 12, 0.0)))
            throw new IllegalStateException("configureSolver: " + (int) lastCode.invokeExact());

        MemorySegment pinned = arena.allocate(BOOL);
        pinned.set(JAVA_BYTE, 0L, (byte) 1);

        // ⟦先将下垂量写入粒子：每条边的静止长度取|Lay the sag into the particles first: every edge takes its rest length⟧
        // ⟦其添加时的间距，因此静止形状已经是一条曲线。|from the spacing it is added in, so the rest shape is already a curve.⟧
        for (int i = 0; i < NODES; i++) {
            double t = (double) i / (NODES - 1);
            double x = SPAN * t;
            double y = DECK_Y - SAG * 4.0 * t * (1.0 - t);
            boolean pin = i == 0 || i == NODES - 1;
            double mass = pin ? LINK_MASS : DECK_MASS;
            int p = (int) addParticle.invokeExact(world, rope, x, y, z, mass, pin ? pinned : free);
            if (p < 0) throw new IllegalStateException("addParticle: " + (int) lastCode.invokeExact());
        }

        for (int i = 0; i + 1 < NODES; i++)
            if (!ok((MemorySegment) addDistance.invokeExact(
                    (SegmentAllocator) arena, world, rope, i, i + 1, STRETCH)))
                throw new IllegalStateException("segment " + i + ": " + (int) lastCode.invokeExact());

        for (int i = 0; i + 2 < NODES; i++) {
            if (!ok((MemorySegment) addBending.invokeExact(
                    (SegmentAllocator) arena, world, rope, i, i + 2)))
                throw new IllegalStateException("bend " + i + ": " + (int) lastCode.invokeExact());
            if (!ok((MemorySegment) setCompliance.invokeExact(
                    (SegmentAllocator) arena, world, rope, (NODES - 1) + i, BENDING)))
                throw new IllegalStateException("bend compliance " + i + ": " + (int) lastCode.invokeExact());
        }
        return rope;
    }

    private static long[] buildPlanks(Arena arena, MemorySegment world, MethodHandle lastCode,
                                      MethodHandle builderCreate, MethodHandle setTranslation,
                                      MethodHandle builderBuild, MethodHandle insertBody,
                                      MethodHandle obbCreate, MethodHandle colliderBuild,
                                      MethodHandle insertCollider) throws Throwable {
        long[] planks = new long[PLANKS];
        for (int k = 0; k < PLANKS; k++) {
            int i = 1 + 2 * k;                        // ⟦每两个节点一块木板|one plank every two nodes⟧
            double t = (double) i / (NODES - 1);
            double x = SPAN * t;
            double y = DECK_Y - SAG * 4.0 * t * (1.0 - t);

            MemorySegment builder = (MemorySegment) builderCreate.invokeExact(2);  // ⟦运动学|kinematic⟧
            setTranslation.invokeExact(builder, vec(arena, x, y, 0.0));
            long body = (long) insertBody.invokeExact(
                    world, (MemorySegment) builderBuild.invokeExact(builder));
            if (body == 0L) throw new IllegalStateException("insert body: " + (int) lastCode.invokeExact());

            MemorySegment obb = arena.allocate(OBB);
            obb.set(C_DOUBLE, 0L, 0.0);               // ⟦中心|centre⟧
            obb.set(C_DOUBLE, 8L, 0.0);
            obb.set(C_DOUBLE, 16L, 0.0);
            obb.set(C_DOUBLE, 24L, PLANK_HALF_X);     // ⟦半尺寸|half extents⟧
            obb.set(C_DOUBLE, 32L, PLANK_HALF_Y);
            obb.set(C_DOUBLE, 40L, HALF_WIDTH + 0.1);
            obb.set(C_DOUBLE, 48L, 0.0);              // ⟦单位旋转|identity rotation⟧
            obb.set(C_DOUBLE, 56L, 0.0);
            obb.set(C_DOUBLE, 64L, 0.0);
            obb.set(C_DOUBLE, 72L, 1.0);

            MemorySegment collider = (MemorySegment) colliderBuild.invokeExact(
                    (MemorySegment) obbCreate.invokeExact(obb));
            long colliderHandle = (long) insertCollider.invokeExact(world, collider, body);
            planks[k] = body;
        }
        return planks;
    }

    private static void updatePlanks(Arena arena, MemorySegment world, long[] planks,
                                     MemorySegment posA, MemorySegment posB,
                                     MethodHandle setPose, MemorySegment wake,
                                     MethodHandle lastCode) throws Throwable {
        for (int k = 0; k < planks.length; k++) {
            int i = 1 + 2 * k;
            double x = 0.5 * (posA.get(C_DOUBLE, 24L * i) + posB.get(C_DOUBLE, 24L * i));
            double y = 0.5 * (posA.get(C_DOUBLE, 24L * i + 8) + posB.get(C_DOUBLE, 24L * i + 8));
            double z = 0.5 * (posA.get(C_DOUBLE, 24L * i + 16) + posB.get(C_DOUBLE, 24L * i + 16));

            // ⟦桥面跟随所悬挂缆索的斜率。|The deck follows the slope of the cable it hangs from.⟧
            double dx = posA.get(C_DOUBLE, 24L * (i + 1)) - posA.get(C_DOUBLE, 24L * (i - 1));
            double dy = posA.get(C_DOUBLE, 24L * (i + 1) + 8) - posA.get(C_DOUBLE, 24L * (i - 1) + 8);
            double pitch = Math.atan2(dy, dx);
            double qz = Math.sin(0.5 * pitch);
            double qw = Math.cos(0.5 * pitch);
            if (!ok((MemorySegment) setPose.invokeExact(
                    (SegmentAllocator) arena, world, planks[k],
                    vec(arena, x, y, z), quat(arena, 0.0, 0.0, qz, qw), wake)))
                throw new IllegalStateException("plank " + k + ": " + (int) lastCode.invokeExact());
        }
    }

    private static void report(Arena arena, MemorySegment world, int cable, MemorySegment pos,
                               int n, MethodHandle readStress, MethodHandle lastCode) throws Throwable {
        double lowest = Double.POSITIVE_INFINITY;
        for (int i = 0; i < n; i++)
            lowest = Math.min(lowest, pos.get(C_DOUBLE, 24L * i + 8));

        int edges = (int) readStress.invokeExact(world, cable, MemorySegment.NULL, 0);
        MemorySegment strain = arena.allocate(8L * edges, 8);
        if ((int) readStress.invokeExact(world, cable, strain, edges) != edges)
            throw new IllegalStateException("readStress: " + (int) lastCode.invokeExact());
        int peakEdge = -1;
        double peak = 0.0;
        for (int e = 0; e < edges; e++) {
            double s = strain.get(C_DOUBLE, 8L * e);
            if (s > peak) {
                peak = s;
                peakEdge = e;
            }
        }
        System.out.printf("sag %.3f m, peak strain %.5f on edge %d%n",
                DECK_Y - lowest, peak, peakEdge);
    }
}"##;

/// Rope tutorial — particles, pinned ends, distance constraints and bending,
/// a hanging load measured through sag and strain, and a plank bridge built
/// from the same pieces.
///
/// Prose lives in `i18n/locales/*.ftl` (`rp-*`); the Java snippets live in the
/// constants above so the site's i18n pipeline can never mangle a brace.
pub fn RopeTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-rope", class: "doc-section",

            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("rp-tag") } }
                    h1 { class: "page-title", { t!("rp-title") } }
                    p { class: "page-desc", { t!("rp-desc") } }
                }
                div { class: "page-index", "T·18" }
            }

            // ── Opening ─────────────────────────────────────────────────
            div { class: "section-card",
                p { class: "p-lead", { t!("rp-intro") } }
            }

            // ── 1. Particles, mass and pinning ──────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rp-s1-title") } }
                p { class: "p-lead", { t!("rp-s1-p1") } }
                p { class: "p-muted", { t!("rp-s1-p2") } }
                p { class: "p-muted", { t!("rp-s1-p3") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(RP_S1_PARTICLES) } } }
                }
                p { class: "p-muted", { t!("rp-s1-p4") } }
            }

            // ── 2. The solver and the step ──────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rp-s2-title") } }
                p { class: "p-lead", { t!("rp-s2-p1") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("rp-s2-th1") } }
                            th { { t!("rp-s2-th2") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("rp-s2-r1c1") } }
                                td { { t!("rp-s2-r1c2") } }
                            }
                            tr {
                                td { { t!("rp-s2-r2c1") } }
                                td { { t!("rp-s2-r2c2") } }
                            }
                            tr {
                                td { { t!("rp-s2-r3c1") } }
                                td { { t!("rp-s2-r3c2") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("rp-s2-p2") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(RP_S2_SOLVER) } } }
                }
                p { class: "p-muted", { t!("rp-s2-p3") } }
            }

            // ── 3. Edges and bending ────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rp-s3-title") } }
                p { class: "p-lead", { t!("rp-s3-p1") } }
                p { class: "p-muted", { t!("rp-s3-p2") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(RP_S3_EDGES) } } }
                }
                p { class: "p-muted", { t!("rp-s3-p3") } }
                p { class: "p-muted", { t!("rp-s3-p4") } }
            }

            // ── 4. A load, and the sag and tension read-back ─────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rp-s4-title") } }
                p { class: "p-lead", { t!("rp-s4-p1") } }
                p { class: "p-muted", { t!("rp-s4-p2") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(RP_S4_LOAD) } } }
                }
                p { class: "p-muted", { t!("rp-s4-p3") } }
                p { class: "p-muted", { t!("rp-s4-p4") } }
            }

            // ── 5. Self-collision ───────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rp-s5-title") } }
                p { class: "p-lead", { t!("rp-s5-p1") } }
                p { class: "p-muted", { t!("rp-s5-p2") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(RP_S5_SELF) } } }
                }
                p { class: "p-muted", { t!("rp-s5-p3") } }
            }

            // ── 6. The complete scene: a plank bridge ───────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rp-s6-title") } }
                p { class: "p-lead", { t!("rp-s6-p1") } }
                p { class: "p-muted", { t!("rp-s6-p2") } }
                // The same scene in four hosts: C, Java/JNI, Java/FFM and Rust.
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(RP_S6_BRIDGE_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(RP_S6_BRIDGE) } } }
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(RP_S6_BRIDGE_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(RP_S6_BRIDGE_RUST) } } }
                }
                p { class: "p-muted", { t!("rp-s6-p3") } }
            }

        }
    }
}
