use dioxus::prelude::*;
use dioxus_i18n::t;

// Code lives in module constants, never in an `rsx!` literal: a literal is parsed
// as a format string, so a brace in C or Java would start an interpolation.
// Interpolating the constant as an expression renders the text verbatim.

const RD_S2_C1: &str = r##"// ⟦五条链，一个增益。softArticulationCreate 没有刚度参数对：|Five chains, one gain. softArticulationCreate has no stiffness argument pair:⟧
// ⟦弹簧刚度在这里固定，C 阻尼参数会检查，但|the spring stiffness is fixed here, and the C damping argument is checked and⟧
// ⟦随后不传递，因此 Java 入口完全不提供它。|then not forwarded, so the Java entry does not offer it at all.⟧
static long chain(long world, double bx, double by, double bz,
                  double dx, double dy, double dz,
                  double ax, double ay, double az,
                  int links, double radius, double mass, double[] pose) {
    try (Arena arena = Arena.ofConfined()) {
        MemorySegment t = arena.allocate(8L * Math.max(1, pose.length), 8);
        for (int i = 0; i < pose.length; i++) t.set(ValueLayout.JAVA_DOUBLE, 8L * i, pose[i]);
        long id = softArticulationCreate(world, bx, by, bz, dx, dy, dz, ax, ay, az,
                links, radius, mass, pose.length == 0 ? 0 : t.address(), pose.length, 2500.0);
        if (id == -1) throw new IllegalStateException("articulation: " + abiLastErrorCode());
        return id;
    }
}

long torso = chain(world, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0,
                   3, 0.18, 8.0, new double[] { 0.0, 0.0 });   // ⟦绕 +x 铰接|hinges about +x⟧
long armR  = chain(world, 0.18, 1.36, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
                   3, 0.12, 3.0, new double[] { -0.30, -0.20 });
long armL  = chain(world, -0.18, 1.36, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
                   3, 0.12, 3.0, new double[] { 0.30, 0.20 });
long legR  = chain(world, 0.16, 0.82, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0, 0.0,
                   3, 0.13, 3.0, new double[] { 0.10, -0.05 });
long legL  = chain(world, -0.16, 0.82, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0, 0.0,
                   3, 0.13, 3.0, new double[] { -0.10, 0.05 });"##;

const RD_S2_C2: &str = r##"// ⟦每个肢体根部一个旋转关节。两个坐标系都未旋转，因此锚点是|One revolute joint per limb root. Both frames are unrotated, so the anchor is⟧
// ⟦一个普通偏移；接触被关闭，因为根部一开始就相互接触。|a plain offset, and contacts are switched off because the roots start touching.⟧
static long stitch(long world, long parent, long root,
                   double ax, double ay, double az,
                   double lx, double ly, double lz) {
    long jb = jointBuilderCreate(1 /* ⟦Revolute|Revolute⟧ */, ax, ay, az, 0.0, 0.0);
    jointBuilderSetContactsEnabled(jb, 0);
    jointBuilderSetLocalAnchor1(jb, lx, ly, lz);
    jointBuilderSetLocalAnchor2(jb, 0.0, 0.0, 0.0);
    long joint = worldInsertMultibodyJoint(world, parent, root, jb, 1);
    if (joint == -1) throw new IllegalStateException("stitch: " + abiLastErrorCode());
    return joint;
}

long pelvis = softArticulationLinkHandle(world, torso, 0);   // ⟦连杆 0 是基座|link 0 is the base⟧
long chest  = softArticulationLinkHandle(world, torso, 1);

// ⟦手臂绕 +z 铰接（沿身体侧面上下），腿绕 +x 铰接（前后）。|The arms hinge about +z (up and down the side), the legs about +x (fore and aft).⟧
long[] stitchJoints = {
    stitch(world, chest,  softArticulationLinkHandle(world, armR, 0), 0.0, 0.0, 1.0,
           0.18,  0.00, 0.0),
    stitch(world, chest,  softArticulationLinkHandle(world, armL, 0), 0.0, 0.0, 1.0,
           -0.18,  0.00, 0.0),
    stitch(world, pelvis, softArticulationLinkHandle(world, legR, 0), 1.0, 0.0, 0.0,
           0.16, -0.18, 0.0),
    stitch(world, pelvis, softArticulationLinkHandle(world, legL, 0), 1.0, 0.0, 0.0,
           -0.16, -0.18, 0.0),
};

// ⟦每个关节都固定了其根部。缝合后的根部必须在|Every articulation fixed its root. A stitched root must be dynamic before the⟧
// ⟦第一步之前设为动态，否则合并后的树无法移动它。|first step, or the merged tree cannot move it.⟧
for (long root : new long[] {
        softArticulationLinkHandle(world, armR, 0), softArticulationLinkHandle(world, armL, 0),
        softArticulationLinkHandle(world, legR, 0), softArticulationLinkHandle(world, legL, 0) })
    if (!rigidBodySetStatus(world, root, 0 /* ⟦Dynamic|Dynamic⟧ */, 1))
        throw new IllegalStateException("root: " + abiLastErrorCode());"##;

const RD_S3_C1: &str = r##"// ⟦传给创建调用的数组是初始姿态：三条连杆的链|The array handed to the create call is the initial pose: a three link chain⟧
// ⟦有两个关节，因此接收两个目标，按关节索引。|has two joints, so it takes two targets, indexed by joint.⟧
long armR = chain(world, 0.18, 1.36, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
                  3, 0.12, 3.0, new double[] { -0.30, -0.20 });   // ⟦关节 0、关节 1|joint 0, joint 1⟧

// ⟦镜像侧镜像的是符号，而不是铰链。|The mirrored side mirrors the sign, not the hinge.⟧
long armL = chain(world, -0.18, 1.36, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
                  3, 0.12, 3.0, new double[] { 0.30, 0.20 });

// ⟦重新定向复用创建时存储的刚度，并唤醒整条链。|Retargeting reuses the stiffness stored at creation and wakes the whole chain.⟧
if (!softArticulationSetJointTarget(world, armR, 1, -0.55))
    throw new IllegalStateException("retarget: " + abiLastErrorCode());"##;

const RD_S4_C1: &str = r##"long links = softArticulationLinkCount(world, torso);
if (links != 3) throw new IllegalStateException("links: " + links);

long pelvis = softArticulationLinkHandle(world, torso, 0);
long chest  = softArticulationLinkHandle(world, torso, 1);
if (pelvis == -1 || chest == -1)                     // ⟦C 返回 0，Java 报告 -1|C returns 0, Java reports -1⟧
    throw new IllegalStateException("link: " + abiLastErrorCode());

// ⟦骨盆上的一个盒子。密度为零会保留关节已设置的质量。|A box on the pelvis. Density zero keeps the mass the articulation already set.⟧
long box = colliderBuilderCreate(1 /* ⟦Cuboid|Cuboid⟧ */, 0.20, 0.14, 0.14);
colliderBuilderSetDensity(box, 0.0);
worldInsertColliderWithParent(world, colliderBuilderBuild(box), pelvis);

// ⟦沿脊柱的一根骨：从当前连杆中心到下一个连杆中心。|A bone along the spine: from this link centre to the next link centre.⟧
long spine = colliderBuilderCreateCapsule(0.0, 0.0, 0.0, 0.0, 0.36, 0.0, 0.18);
colliderBuilderSetDensity(spine, 0.0);
worldInsertColliderWithParent(world, colliderBuilderBuild(spine), chest);

// ⟦姿态读取：连杆句柄是普通的刚体句柄。|The pose readout: a link handle is an ordinary rigid-body handle.⟧
try (Arena arena = Arena.ofConfined()) {
    MemorySegment p = arena.allocate(24, 8);         // ⟦Vec3 = 3 个 double|Vec3 = 3 doubles⟧
    rigidBodyGetTranslationOut(world, chest, p.address());
    System.out.printf("chest y %.3f%n", p.get(ValueLayout.JAVA_DOUBLE, 8));
}"##;

const RD_S5_C1: &str = r##"// ⟦1. 切断所有伺服。多体关节以其子刚体为键，并且两种|1. Cut every servo. A multibody joint is keyed by its child body and both⟧
// ⟦句柄族都以相同方式打包索引和代次，因此打包后的句柄|handle families pack index and generation the same way, so the packed handle⟧
// ⟦属于连杆 i，并指向驱动它的关节。|of link i addresses the joint that drives it.⟧
for (long id : new long[] { torso, armR, armL, legR, legL }) {
    long count = softArticulationLinkCount(world, id);
    for (int i = 1; i < count; i++)                  // ⟦连杆 0 没有父关节|link 0 has no parent joint⟧
        if (!worldMultibodyJointSetMaxForce(
                world, softArticulationLinkHandle(world, id, i), 3 /* ⟦AngX|AngX⟧ */, 0.0))
            throw new IllegalStateException("cut: " + abiLastErrorCode());
}

// ⟦2. 缝合关节是普通的多体关节：它们的句柄来自|2. The stitch joints are ordinary multibody joints: their handles came back⟧
// ⟦插入操作返回，因此同样适用上限。|from the insert, so the same cap applies.⟧
for (long joint : stitchJoints)
    if (!worldMultibodyJointSetMaxForce(world, joint, 3 /* ⟦AngX|AngX⟧ */, 0.0))
        throw new IllegalStateException("cut stitch: " + abiLastErrorCode());

// ⟦3. 松开支架，把玩偶推向楼梯。|3. Release the stand and shove the doll toward the flight.⟧
if (!rigidBodySetStatus(world, pelvis, 0 /* ⟦Dynamic|Dynamic⟧ */, 1))
    throw new IllegalStateException("release: " + abiLastErrorCode());
rigidBodyApplyImpulse(world, chest, 0.0, 0.0, 30.0, 1);"##;

const RD_S6_C1: &str = r##"import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class Ragdoll {
    private static final int DYNAMIC = 0, FIXED = 1;     // ⟦BodyStatus_Dynamic, BodyStatus_Fixed|BodyStatus_Dynamic, BodyStatus_Fixed⟧
    private static final int CUBOID = 1;                 // ⟦ShapeType_Cuboid|ShapeType_Cuboid⟧
    private static final int REVOLUTE = 1, ANGX = 3;     // ⟦关节类型标签，弹簧轴|joint type tag, spring axis⟧
    private static final double SERVO = 2500.0;          // ⟦所有关节共用的那一个增益|the one gain every joint shares⟧

    private static long chain(long world, double bx, double by, double bz,
                              double dx, double dy, double dz,
                              double ax, double ay, double az,
                              int links, double radius, double mass, double[] pose) {
        try (Arena arena = Arena.ofConfined()) {
            MemorySegment t = arena.allocate(8L * Math.max(1, pose.length), 8);
            for (int i = 0; i < pose.length; i++) t.set(ValueLayout.JAVA_DOUBLE, 8L * i, pose[i]);
            long id = softArticulationCreate(world, bx, by, bz, dx, dy, dz, ax, ay, az,
                    links, radius, mass, pose.length == 0 ? 0 : t.address(), pose.length, SERVO);
            if (id == -1) throw new IllegalStateException("articulation: " + abiLastErrorCode());
            return id;
        }
    }

    private static long stitch(long world, long parent, long root,
                               double ax, double ay, double az,
                               double lx, double ly, double lz) {
        long jb = jointBuilderCreate(REVOLUTE, ax, ay, az, 0.0, 0.0);
        jointBuilderSetContactsEnabled(jb, 0);
        jointBuilderSetLocalAnchor1(jb, lx, ly, lz);
        jointBuilderSetLocalAnchor2(jb, 0.0, 0.0, 0.0);
        long joint = worldInsertMultibodyJoint(world, parent, root, jb, 1);
        if (joint == -1) throw new IllegalStateException("stitch: " + abiLastErrorCode());
        return joint;
    }

    private static void box(long world, long body, double hx, double hy, double hz) {
        long cb = colliderBuilderCreate(CUBOID, hx, hy, hz);
        colliderBuilderSetDensity(cb, 0.0);          // ⟦连杆质量保持原位|the link's mass stays where it is⟧
        worldInsertColliderWithParent(world, colliderBuilderBuild(cb), body);
    }

    private static void bone(long world, long body, double bx, double by, double bz, double radius) {
        long cb = colliderBuilderCreateCapsule(0.0, 0.0, 0.0, bx, by, bz, radius);
        colliderBuilderSetDensity(cb, 0.0);
        worldInsertColliderWithParent(world, colliderBuilderBuild(cb), body);
    }

    public static void main(String[] args) {
        System.load(args[0]);
        long world = worldCreate(0.0, -9.81, 0.0);

        // ⟦楼梯：y 0 处的平台和五级台阶，每级低 30 cm。|The flight: a landing at y 0 and five slabs, each 30 cm lower.⟧
        long lb = rigidBodyBuilderCreate(FIXED);
        rigidBodyBuilderSetTranslation(lb, 0.0, -0.15, 0.0);
        long landing = worldInsertRigidBody(world, rigidBodyBuilderBuild(lb));
        worldInsertColliderWithParent(world,
                colliderBuilderBuild(colliderBuilderCreate(CUBOID, 1.0, 0.15, 0.6)), landing);
        for (int i = 0; i < 5; i++) {
            long sb = rigidBodyBuilderCreate(FIXED);
            rigidBodyBuilderSetTranslation(sb, 0.0, -0.45 - 0.3 * i, 0.85 + 0.5 * i);
            long step = worldInsertRigidBody(world, rigidBodyBuilderBuild(sb));
            worldInsertColliderWithParent(world,
                    colliderBuilderBuild(colliderBuilderCreate(CUBOID, 1.0, 0.15, 0.25)), step);
        }

        // ⟦玩偶：躯干加两条手臂和两条腿，全部在根部固定。|The doll: torso plus two arms and two legs, all pinned at their roots.⟧
        long torso = chain(world, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0,
                3, 0.18, 8.0, new double[] { 0.0, 0.0 });
        long armR = chain(world, 0.18, 1.36, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
                3, 0.12, 3.0, new double[] { -0.30, -0.20 });
        long armL = chain(world, -0.18, 1.36, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
                3, 0.12, 3.0, new double[] { 0.30, 0.20 });
        long legR = chain(world, 0.16, 0.82, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0, 0.0,
                3, 0.13, 3.0, new double[] { 0.10, -0.05 });
        long legL = chain(world, -0.16, 0.82, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0, 0.0,
                3, 0.13, 3.0, new double[] { -0.10, 0.05 });

        long pelvis = softArticulationLinkHandle(world, torso, 0);
        long chest = softArticulationLinkHandle(world, torso, 1);

        // ⟦手臂在胸部绕 +z 铰接，腿在骨盆下方绕 +x 铰接。|Arms hinge about +z at the chest, legs about +x under the pelvis.⟧
        long[] stitchJoints = {
            stitch(world, chest, softArticulationLinkHandle(world, armR, 0), 0.0, 0.0, 1.0,
                    0.18, 0.0, 0.0),
            stitch(world, chest, softArticulationLinkHandle(world, armL, 0), 0.0, 0.0, 1.0,
                    -0.18, 0.0, 0.0),
            stitch(world, pelvis, softArticulationLinkHandle(world, legR, 0), 1.0, 0.0, 0.0,
                    0.16, -0.18, 0.0),
            stitch(world, pelvis, softArticulationLinkHandle(world, legL, 0), 1.0, 0.0, 0.0,
                    -0.16, -0.18, 0.0),
        };
        long[] roots = {
            softArticulationLinkHandle(world, armR, 0), softArticulationLinkHandle(world, armL, 0),
            softArticulationLinkHandle(world, legR, 0), softArticulationLinkHandle(world, legL, 0),
        };
        for (long root : roots)
            if (!rigidBodySetStatus(world, root, DYNAMIC, 1))
                throw new IllegalStateException("root: " + abiLastErrorCode());

        // ⟦形状：骨盆上的盒子，每个肢体连杆一根骨，脊柱上一根骨。|Shapes: a box on the pelvis, one bone per limb link, one bone up the spine.⟧
        box(world, pelvis, 0.20, 0.14, 0.14);
        bone(world, chest, 0.0, 0.36, 0.0, 0.18);
        for (int i = 0; i < 3; i++) {
            bone(world, softArticulationLinkHandle(world, armR, i), 0.24, 0.0, 0.0, 0.12);
            bone(world, softArticulationLinkHandle(world, armL, i), -0.24, 0.0, 0.0, 0.12);
            bone(world, softArticulationLinkHandle(world, legR, i), 0.0, -0.26, 0.0, 0.13);
            bone(world, softArticulationLinkHandle(world, legL, i), 0.0, -0.26, 0.0, 0.13);
        }

        // ⟦三秒站立姿态，让伺服稳定下来。|Three seconds of standing pose so the servos settle.⟧
        for (int s = 0; s < 180; s++) worldStep(world, 1.0 / 60.0);

        // ⟦瘫软：在伺服所在的角轴上把每个伺服的上限设为零力。|Go limp: cap every servo at zero force on the angular axis it lives on.⟧
        for (long id : new long[] { torso, armR, armL, legR, legL }) {
            long count = softArticulationLinkCount(world, id);
            for (int i = 1; i < count; i++)
                if (!worldMultibodyJointSetMaxForce(
                        world, softArticulationLinkHandle(world, id, i), ANGX, 0.0))
                    throw new IllegalStateException("cut: " + abiLastErrorCode());
        }
        for (long joint : stitchJoints)
            if (!worldMultibodyJointSetMaxForce(world, joint, ANGX, 0.0))
                throw new IllegalStateException("cut stitch: " + abiLastErrorCode());

        // ⟦解除骨盆固定：多体根在下一|Unpin the pelvis: the multibody root turns into a free joint on the next⟧
        // ⟦步变成自由关节，因此整棵树可以平移和旋转。|step, so the whole tree can translate and rotate.⟧
        if (!rigidBodySetStatus(world, pelvis, DYNAMIC, 1))
            throw new IllegalStateException("release: " + abiLastErrorCode());
        rigidBodyApplyImpulse(world, chest, 0.0, 0.0, 30.0, 1);

        // ⟦沿楼梯下行十秒，每两秒打印骨盆。|Ten seconds down the flight, the pelvis printed every two.⟧
        try (Arena arena = Arena.ofConfined()) {
            MemorySegment p = arena.allocate(24, 8);             // ⟦Vec3 = 3 个 double|Vec3 = 3 doubles⟧
            for (int s = 1; s <= 600; s++) {
                worldStep(world, 1.0 / 60.0);
                if (abiLastErrorCode() != 0)
                    throw new IllegalStateException("step: " + abiLastErrorCode());
                if (s % 120 != 0) continue;
                rigidBodyGetTranslationOut(world, pelvis, p.address());
                System.out.printf("t %4.1f s  pelvis x %6.2f  y %6.2f  z %6.2f%n", s / 60.0,
                        p.get(ValueLayout.JAVA_DOUBLE, 0),
                        p.get(ValueLayout.JAVA_DOUBLE, 8),
                        p.get(ValueLayout.JAVA_DOUBLE, 16));
            }
        }
        worldDestroy(world);
    }
}"##;

const RD_S6_MAIN_C: &str = r##"// ⟦ragdoll.c - 五条链、一棵缝合的树、一个平衡姿态，然后是无力的关节。|ragdoll.c - five chains, one stitched tree, a balance pose, then limp joints.⟧
// ⟦构建：cc ragdoll.c -I crates/mps-core/include -L target/release -lmps|build: cc ragdoll.c -I crates/mps-core/include -L target/release -lmps⟧
#include <stdint.h>
#include <stdio.h>

#include "rigid_body.h"

#define DYNAMIC  0   /* ⟦BodyStatus_Dynamic|BodyStatus_Dynamic⟧ */
#define FIXED    1   /* ⟦BodyStatus_Fixed|BodyStatus_Fixed⟧ */
#define CUBOID   1   /* ⟦ShapeType_Cuboid|ShapeType_Cuboid⟧ */
#define REVOLUTE 1   /* ⟦JointTypeDesc_Revolute|JointTypeDesc_Revolute⟧ */
#define ANGX     3   /* ⟦JointAxisDesc_AngX|JointAxisDesc_AngX⟧ */

static uint32_t chain(struct WorldHandle *world,
                      double bx, double by, double bz,
                      double dx, double dy, double dz,
                      double ax, double ay, double az,
                      uint32_t links, double radius, double mass,
                      const double *pose, uint32_t pose_len) {
    /* ⟦C 调用接受 Java 入口不提供的阻尼；0.0 是|The C call takes the damping the Java entry does not offer; 0.0 is the⟧
       ⟦JNI 包装层传递的值。|value the JNI wrapper forwards.⟧ */
    uint32_t id = articulation_body_create(world,
            (struct Vec3){ bx, by, bz }, (struct Vec3){ dx, dy, dz },
            (struct Vec3){ ax, ay, az }, links, radius, mass,
            pose, pose_len, 2500.0, 0.0);
    if (id == UINT32_MAX) fprintf(stderr, "articulation: %s\n", last_error_message());
    return id;
}

static RigidBodyHandleRaw link(struct WorldHandle *world, uint32_t id, uint32_t index) {
    RigidBodyHandleRaw body = articulation_body_link_handle(world, id, index);
    if (body == 0) fprintf(stderr, "link: %s\n", last_error_message());
    return body;
}

static uint64_t stitch(struct WorldHandle *world, RigidBodyHandleRaw parent,
                       RigidBodyHandleRaw root, struct Vec3 axis, struct Vec3 anchor) {
    struct JointBuilderHandle *jb =
        joint_builder_create(REVOLUTE, axis, 0.0, 0.0);
    joint_builder_set_contacts_enabled(jb, Bool_FALSE);
    joint_builder_set_local_anchor1(jb, anchor);
    joint_builder_set_local_anchor2(jb, (struct Vec3){ 0.0, 0.0, 0.0 });
    uint64_t joint = world_insert_multibody_joint(world, parent, root, jb, Bool_TRUE);
    if (joint == 0) fprintf(stderr, "stitch: %s\n", last_error_message());
    return joint;
}

static void cuboid(struct WorldHandle *world, RigidBodyHandleRaw body,
                   double hx, double hy, double hz) {
    struct ColliderBuilderHandle *cb =
        collider_builder_create(CUBOID, (struct Vec3){ hx, hy, hz });
    world_insert_collider_with_parent(world, collider_builder_build(cb), body);
}

static void box(struct WorldHandle *world, RigidBodyHandleRaw body,
                double hx, double hy, double hz) {
    struct ColliderBuilderHandle *cb =
        collider_builder_create(CUBOID, (struct Vec3){ hx, hy, hz });
    collider_builder_set_density(cb, 0.0);   /* ⟦连杆质量保持原位|the link's mass stays where it is⟧ */
    world_insert_collider_with_parent(world, collider_builder_build(cb), body);
}

static void bone(struct WorldHandle *world, RigidBodyHandleRaw body,
                 double bx, double by, double bz, double radius) {
    struct ColliderBuilderHandle *cb = collider_builder_create_capsule(
        (struct Capsule){ { 0.0, 0.0, 0.0 }, { bx, by, bz }, radius });
    collider_builder_set_density(cb, 0.0);
    world_insert_collider_with_parent(world, collider_builder_build(cb), body);
}

int main(void) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    if (world == NULL) return 1;

    /* ⟦楼梯：y 0 处的平台和五级台阶，每级低 30 cm。|The flight: a landing at y 0 and five slabs, each 30 cm lower.⟧ */
    struct RigidBodyBuilderHandle *lb = rigid_body_builder_create(FIXED);
    rigid_body_builder_set_translation(lb, (struct Vec3){ 0.0, -0.15, 0.0 });
    RigidBodyHandleRaw landing =
        world_insert_rigid_body(world, rigid_body_builder_build(lb));
    cuboid(world, landing, 1.0, 0.15, 0.6);
    for (int i = 0; i < 5; i++) {
        struct RigidBodyBuilderHandle *sb = rigid_body_builder_create(FIXED);
        rigid_body_builder_set_translation(sb,
                (struct Vec3){ 0.0, -0.45 - 0.3 * i, 0.85 + 0.5 * i });
        RigidBodyHandleRaw slab =
            world_insert_rigid_body(world, rigid_body_builder_build(sb));
        cuboid(world, slab, 1.0, 0.15, 0.25);
    }

    /* ⟦玩偶：躯干加两条手臂和两条腿，全部在根部固定。|The doll: torso plus two arms and two legs, all pinned at their roots.⟧ */
    static const double torso_pose[2] = { 0.0, 0.0 };
    static const double arm_r_pose[2] = { -0.30, -0.20 };
    static const double arm_l_pose[2] = { 0.30, 0.20 };
    static const double leg_r_pose[2] = { 0.10, -0.05 };
    static const double leg_l_pose[2] = { -0.10, 0.05 };

    uint32_t torso = chain(world, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0,
                           3, 0.18, 8.0, torso_pose, 2);
    uint32_t arm_r = chain(world, 0.18, 1.36, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
                           3, 0.12, 3.0, arm_r_pose, 2);
    uint32_t arm_l = chain(world, -0.18, 1.36, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
                           3, 0.12, 3.0, arm_l_pose, 2);
    uint32_t leg_r = chain(world, 0.16, 0.82, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0, 0.0,
                           3, 0.13, 3.0, leg_r_pose, 2);
    uint32_t leg_l = chain(world, -0.16, 0.82, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0, 0.0,
                           3, 0.13, 3.0, leg_l_pose, 2);
    if (torso == UINT32_MAX || arm_r == UINT32_MAX || arm_l == UINT32_MAX
            || leg_r == UINT32_MAX || leg_l == UINT32_MAX) return 2;

    RigidBodyHandleRaw pelvis = link(world, torso, 0);
    RigidBodyHandleRaw chest = link(world, torso, 1);

    /* ⟦手臂在胸部绕 +z 铰接，腿在骨盆下方绕 +x 铰接。|Arms hinge about +z at the chest, legs about +x under the pelvis.⟧ */
    uint64_t stitch_joints[4];
    stitch_joints[0] = stitch(world, chest, link(world, arm_r, 0),
                              (struct Vec3){ 0.0, 0.0, 1.0 }, (struct Vec3){ 0.18, 0.0, 0.0 });
    stitch_joints[1] = stitch(world, chest, link(world, arm_l, 0),
                              (struct Vec3){ 0.0, 0.0, 1.0 }, (struct Vec3){ -0.18, 0.0, 0.0 });
    stitch_joints[2] = stitch(world, pelvis, link(world, leg_r, 0),
                              (struct Vec3){ 1.0, 0.0, 0.0 }, (struct Vec3){ 0.16, -0.18, 0.0 });
    stitch_joints[3] = stitch(world, pelvis, link(world, leg_l, 0),
                              (struct Vec3){ 1.0, 0.0, 0.0 }, (struct Vec3){ -0.16, -0.18, 0.0 });
    for (int j = 0; j < 4; j++) {
        if (stitch_joints[j] == 0) return 3;
    }

    /* ⟦每个关节都固定了其根部；缝合后的根部必须是动态的。|Every articulation fixed its root; a stitched root must be dynamic.⟧ */
    RigidBodyHandleRaw roots[4] = {
        link(world, arm_r, 0), link(world, arm_l, 0),
        link(world, leg_r, 0), link(world, leg_l, 0),
    };
    for (int i = 0; i < 4; i++) {
        if (!rigid_body_set_status(world, roots[i], DYNAMIC, Bool_TRUE)._0) return 4;
    }

    /* ⟦形状：骨盆上的盒子，每个肢体连杆一根骨，脊柱上一根骨。|Shapes: a box on the pelvis, one bone per limb link, one up the spine.⟧ */
    box(world, pelvis, 0.20, 0.14, 0.14);
    bone(world, chest, 0.0, 0.36, 0.0, 0.18);
    for (int i = 0; i < 3; i++) {
        bone(world, link(world, arm_r, i), 0.24, 0.0, 0.0, 0.12);
        bone(world, link(world, arm_l, i), -0.24, 0.0, 0.0, 0.12);
        bone(world, link(world, leg_r, i), 0.0, -0.26, 0.0, 0.13);
        bone(world, link(world, leg_l, i), 0.0, -0.26, 0.0, 0.13);
    }

    /* ⟦三秒站立姿态，让伺服稳定下来。|Three seconds of standing pose so the servos settle.⟧ */
    for (int s = 0; s < 180; s++) world_step(world, 1.0 / 60.0);

    /* ⟦瘫软：在伺服所在的角轴上把每个伺服的上限设为零力。|Go limp: cap every servo at zero force on the angular axis it lives on.⟧ */
    uint32_t chains[5] = { torso, arm_r, arm_l, leg_r, leg_l };
    for (int c = 0; c < 5; c++) {
        uint32_t count = articulation_body_link_count(world, chains[c]);
        for (uint32_t i = 1; i < count; i++) {
            if (!world_multibody_joint_set_max_force(world,
                    link(world, chains[c], i), ANGX, 0.0)._0) return 5;
        }
    }
    for (int j = 0; j < 4; j++) {
        if (!world_multibody_joint_set_max_force(world,
                stitch_joints[j], ANGX, 0.0)._0) return 6;
    }

    /* ⟦解除骨盆固定：多体根在下一步变成自由关节。|Unpin the pelvis: the multibody root turns into a free joint next step.⟧ */
    if (!rigid_body_set_status(world, pelvis, DYNAMIC, Bool_TRUE)._0) return 7;
    rigid_body_apply_impulse(world, chest, (struct Vec3){ 0.0, 0.0, 30.0 }, Bool_TRUE);

    /* ⟦沿楼梯下行十秒，每两秒打印骨盆。|Ten seconds down the flight, the pelvis printed every two.⟧ */
    struct Vec3 p;
    for (int s = 1; s <= 600; s++) {
        world_step(world, 1.0 / 60.0);
        if (last_error_code() != ERR_OK) return 8;
        if (s % 120 != 0) continue;
        rigid_body_get_translation_out(world, pelvis, &p);
        printf("t %4.1f s  pelvis x %6.2f  y %6.2f  z %6.2f\n",
               s / 60.0, p.x, p.y, p.z);
    }

    world_destroy(world);
    return 0;
}"##;

const RD_S6_MAIN_FFM: &str = r##"// ⟦通过 java.lang.foreign 实现的同一场景。这里关节 ID 是 u32：|The same scene through java.lang.foreign. Articulation ids are u32 here:⟧
// ⟦JNI 接口以 -1 报告失败，C ABI 以 0xFFFFFFFF 报告失败。|the JNI surface reports failure as -1, the C ABI as 0xFFFFFFFF.⟧
import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

public final class RagdollFfm {
    static final int DYNAMIC = 0, FIXED = 1, CUBOID = 1, REVOLUTE = 1, ANGX = 3;

    static final MemoryLayout BOOL    = MemoryLayout.structLayout(JAVA_BYTE);
    static final MemoryLayout VEC3    = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
    static final MemoryLayout CAPSULE = MemoryLayout.structLayout(VEC3, VEC3, C_DOUBLE);  // ⟦56 字节|56 bytes⟧

    public static void main(String[] args) throws Throwable {
        Linker linker = Linker.nativeLinker();
        try (Arena arena = Arena.ofConfined()) {
            // ⟦结构体返回值使句柄首先接收一个 SegmentAllocator；|A struct return makes the handle take a SegmentAllocator first;⟧
            // ⟦invokeExact 匹配静态类型，因此按该类型绑定。|invokeExact matches the static type, so bind it as that type.⟧
            SegmentAllocator alloc = arena;
            SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(args[0]), arena);  // ⟦mps_ffm|mps_ffm⟧
            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(args[1]), arena);    // ⟦libmps|libmps⟧

            MethodHandle supportsFfm = down(linker, probe, "abi_supports_ffm",
                    FunctionDescriptor.of(BOOL));
            if (((MemorySegment) supportsFfm.invokeExact(alloc)).get(JAVA_BYTE, 0L) == 0) {
                throw new IllegalStateException("probe: no FFM surface");
            }

            Api api = new Api(linker, lib);
            MemorySegment yes = bool(arena, true);
            MemorySegment world = (MemorySegment) api.worldCreate.invokeExact(
                    vec(arena, 0.0, -9.81, 0.0));

            // ⟦楼梯：y 0 处的平台和五级台阶，每级低 30 cm。|The flight: a landing at y 0 and five slabs, each 30 cm lower.⟧
            MemorySegment lb = (MemorySegment) api.builderCreate.invokeExact(FIXED);
            api.builderSetTranslation.invokeExact(lb, vec(arena, 0.0, -0.15, 0.0));
            long landing = (long) api.insertBody.invokeExact(world,
                    (MemorySegment) api.builderBuild.invokeExact(lb));
            api.cuboid(arena, world, landing, 1.0, 0.15, 0.6);
            for (int i = 0; i < 5; i++) {
                MemorySegment sb = (MemorySegment) api.builderCreate.invokeExact(FIXED);
                api.builderSetTranslation.invokeExact(sb,
                        vec(arena, 0.0, -0.45 - 0.3 * i, 0.85 + 0.5 * i));
                long slab = (long) api.insertBody.invokeExact(world,
                        (MemorySegment) api.builderBuild.invokeExact(sb));
                api.cuboid(arena, world, slab, 1.0, 0.15, 0.25);
            }

            // ⟦玩偶：躯干加两条手臂和两条腿，在根部固定。|The doll: torso plus two arms and two legs, pinned at their roots.⟧
            int torso = api.chain(arena, world, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0,
                    1.0, 0.0, 0.0, 3, 0.18, 8.0, new double[] { 0.0, 0.0 });
            int armR = api.chain(arena, world, 0.18, 1.36, 0.0, 1.0, 0.0, 0.0,
                    0.0, 0.0, 1.0, 3, 0.12, 3.0, new double[] { -0.30, -0.20 });
            int armL = api.chain(arena, world, -0.18, 1.36, 0.0, -1.0, 0.0, 0.0,
                    0.0, 0.0, 1.0, 3, 0.12, 3.0, new double[] { 0.30, 0.20 });
            int legR = api.chain(arena, world, 0.16, 0.82, 0.0, 0.0, -1.0, 0.0,
                    1.0, 0.0, 0.0, 3, 0.13, 3.0, new double[] { 0.10, -0.05 });
            int legL = api.chain(arena, world, -0.16, 0.82, 0.0, 0.0, -1.0, 0.0,
                    1.0, 0.0, 0.0, 3, 0.13, 3.0, new double[] { -0.10, 0.05 });

            long pelvis = api.link(world, torso, 0);
            long chest = api.link(world, torso, 1);

            // ⟦手臂在胸部绕 +z 铰接，腿在骨盆下方绕 +x 铰接。|Arms hinge about +z at the chest, legs about +x under the pelvis.⟧
            long[] stitchJoints = {
                api.stitch(arena, world, chest, api.link(world, armR, 0),
                        0.0, 0.0, 1.0, 0.18, 0.0, 0.0),
                api.stitch(arena, world, chest, api.link(world, armL, 0),
                        0.0, 0.0, 1.0, -0.18, 0.0, 0.0),
                api.stitch(arena, world, pelvis, api.link(world, legR, 0),
                        1.0, 0.0, 0.0, 0.16, -0.18, 0.0),
                api.stitch(arena, world, pelvis, api.link(world, legL, 0),
                        1.0, 0.0, 0.0, -0.16, -0.18, 0.0),
            };

            long[] roots = {
                api.link(world, armR, 0), api.link(world, armL, 0),
                api.link(world, legR, 0), api.link(world, legL, 0),
            };
            for (long root : roots) {
                requireTrue((MemorySegment) api.setStatus.invokeExact(alloc, world, root,
                        DYNAMIC, yes), "root");
            }

            // ⟦形状：骨盆上的盒子，每个肢体连杆一根骨，脊柱上一根骨。|Shapes: a box on the pelvis, one bone per limb link, one up the spine.⟧
            api.box(arena, world, pelvis, 0.20, 0.14, 0.14);
            api.bone(arena, world, chest, 0.0, 0.36, 0.0, 0.18);
            for (int i = 0; i < 3; i++) {
                api.bone(arena, world, api.link(world, armR, i), 0.24, 0.0, 0.0, 0.12);
                api.bone(arena, world, api.link(world, armL, i), -0.24, 0.0, 0.0, 0.12);
                api.bone(arena, world, api.link(world, legR, i), 0.0, -0.26, 0.0, 0.13);
                api.bone(arena, world, api.link(world, legL, i), 0.0, -0.26, 0.0, 0.13);
            }

            // ⟦三秒站立姿态，让伺服稳定下来。|Three seconds of standing pose so the servos settle.⟧
            for (int s = 0; s < 180; s++) api.step.invokeExact(world, 1.0 / 60.0);

            // ⟦瘫软：在伺服所在的角轴上把每个伺服的上限设为零力。|Go limp: cap every servo at zero force on the angular axis it lives on.⟧
            int[] chains = { torso, armR, armL, legR, legL };
            for (int id : chains) {
                int count = (int) api.linkCount.invokeExact(world, id);
                for (int i = 1; i < count; i++) {
                    requireTrue((MemorySegment) api.setMaxForce.invokeExact(alloc, world,
                            api.link(world, id, i), ANGX, 0.0), "cut");
                }
            }
            for (long joint : stitchJoints) {
                requireTrue((MemorySegment) api.setMaxForce.invokeExact(alloc, world,
                        joint, ANGX, 0.0), "cut stitch");
            }

            // ⟦解除骨盆固定：多体根在下一步变成自由关节。|Unpin the pelvis: the multibody root turns into a free joint next step.⟧
            requireTrue((MemorySegment) api.setStatus.invokeExact(alloc, world, pelvis,
                    DYNAMIC, yes), "release");
            requireTrue((MemorySegment) api.applyImpulse.invokeExact(alloc, world, chest,
                    vec(arena, 0.0, 0.0, 30.0), yes), "impulse");

            // ⟦沿楼梯下行十秒，每两秒打印骨盆。|Ten seconds down the flight, the pelvis printed every two.⟧
            MemorySegment p = arena.allocate(VEC3, 8);
            for (int s = 1; s <= 600; s++) {
                api.step.invokeExact(world, 1.0 / 60.0);
                if ((int) api.lastCode.invokeExact() != 0) {
                    throw new IllegalStateException("step " + s);
                }
                if (s % 120 != 0) continue;
                api.readOut.invokeExact(world, pelvis, p);
                System.out.printf("t %4.1f s  pelvis x %6.2f  y %6.2f  z %6.2f%n", s / 60.0,
                        p.get(C_DOUBLE, 0L), p.get(C_DOUBLE, 8L), p.get(C_DOUBLE, 16L));
            }

            api.destroy.invokeExact(world);
        }
    }

    static final class Api {
        final MethodHandle worldCreate, builderCreate, builderSetTranslation, builderBuild,
                insertBody, createCollider, createCapsule, setDensity, colliderBuild,
                insertWithParent, articulationCreate, linkHandle, linkCount, jointCreate,
                contactsEnabled, anchor1, anchor2, insertJoint, setStatus, setMaxForce,
                applyImpulse, step, readOut, lastCode, destroy;

        Api(Linker linker, SymbolLookup lib) {
            worldCreate = down(linker, lib, "world_create", FunctionDescriptor.of(ADDRESS, VEC3));
            builderCreate = down(linker, lib, "rigid_body_builder_create",
                    FunctionDescriptor.of(ADDRESS, JAVA_INT));
            builderSetTranslation = down(linker, lib, "rigid_body_builder_set_translation",
                    FunctionDescriptor.ofVoid(ADDRESS, VEC3));
            builderBuild = down(linker, lib, "rigid_body_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            insertBody = down(linker, lib, "world_insert_rigid_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            createCollider = down(linker, lib, "collider_builder_create",
                    FunctionDescriptor.of(ADDRESS, JAVA_INT, VEC3));
            createCapsule = down(linker, lib, "collider_builder_create_capsule",
                    FunctionDescriptor.of(ADDRESS, CAPSULE));
            setDensity = down(linker, lib, "collider_builder_set_density",
                    FunctionDescriptor.ofVoid(ADDRESS, C_DOUBLE));
            colliderBuild = down(linker, lib, "collider_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            insertWithParent = down(linker, lib, "world_insert_collider_with_parent",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS, JAVA_LONG));
            articulationCreate = down(linker, lib, "articulation_body_create",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, VEC3, VEC3, VEC3, JAVA_INT,
                            C_DOUBLE, C_DOUBLE, ADDRESS, JAVA_INT, C_DOUBLE, C_DOUBLE));
            linkHandle = down(linker, lib, "articulation_body_link_handle",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, JAVA_INT, JAVA_INT));
            linkCount = down(linker, lib, "articulation_body_link_count",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT));
            jointCreate = down(linker, lib, "joint_builder_create",
                    FunctionDescriptor.of(ADDRESS, JAVA_INT, VEC3, C_DOUBLE, C_DOUBLE));
            contactsEnabled = down(linker, lib, "joint_builder_set_contacts_enabled",
                    FunctionDescriptor.ofVoid(ADDRESS, BOOL));
            anchor1 = down(linker, lib, "joint_builder_set_local_anchor1",
                    FunctionDescriptor.ofVoid(ADDRESS, VEC3));
            anchor2 = down(linker, lib, "joint_builder_set_local_anchor2",
                    FunctionDescriptor.ofVoid(ADDRESS, VEC3));
            insertJoint = down(linker, lib, "world_insert_multibody_joint",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, JAVA_LONG, JAVA_LONG,
                            ADDRESS, BOOL));
            setStatus = down(linker, lib, "rigid_body_set_status",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_LONG, JAVA_INT, BOOL));
            setMaxForce = down(linker, lib, "world_multibody_joint_set_max_force",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_LONG, JAVA_INT, C_DOUBLE));
            applyImpulse = down(linker, lib, "rigid_body_apply_impulse",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_LONG, VEC3, BOOL));
            step = down(linker, lib, "world_step",
                    FunctionDescriptor.ofVoid(ADDRESS, C_DOUBLE));
            readOut = down(linker, lib, "rigid_body_get_translation_out",
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_LONG, ADDRESS));
            lastCode = down(linker, lib, "last_error_code", FunctionDescriptor.of(JAVA_INT));
            destroy = down(linker, lib, "world_destroy", FunctionDescriptor.ofVoid(ADDRESS));
        }

        int chain(Arena arena, MemorySegment world, double bx, double by, double bz,
                  double dx, double dy, double dz, double ax, double ay, double az,
                  int links, double radius, double mass, double[] pose) throws Throwable {
            MemorySegment targets = arena.allocate(8L * Math.max(1, pose.length), 8);
            for (int i = 0; i < pose.length; i++) {
                targets.set(C_DOUBLE, 8L * i, pose[i]);
            }
            int id = (int) articulationCreate.invokeExact(world, vec(arena, bx, by, bz),
                    vec(arena, dx, dy, dz), vec(arena, ax, ay, az), links, radius, mass,
                    pose.length == 0 ? MemorySegment.NULL : targets, pose.length, 2500.0, 0.0);
            if (id == -1) throw new IllegalStateException("articulation");
            return id;
        }

        long stitch(Arena arena, MemorySegment world, long parent, long root,
                    double ax, double ay, double az,
                    double lx, double ly, double lz) throws Throwable {
            MemorySegment jb = (MemorySegment) jointCreate.invokeExact(REVOLUTE,
                    vec(arena, ax, ay, az), 0.0, 0.0);
            contactsEnabled.invokeExact(jb, bool(arena, false));
            anchor1.invokeExact(jb, vec(arena, lx, ly, lz));
            anchor2.invokeExact(jb, vec(arena, 0.0, 0.0, 0.0));
            long joint = (long) insertJoint.invokeExact(world, parent, root, jb,
                    bool(arena, true));
            if (joint == 0L) throw new IllegalStateException("stitch");
            return joint;
        }

        long link(MemorySegment world, int id, int index) throws Throwable {
            long body = (long) linkHandle.invokeExact(world, id, index);
            if (body == 0L) throw new IllegalStateException("link");
            return body;
        }

        void cuboid(Arena arena, MemorySegment world, long body,
                    double hx, double hy, double hz) throws Throwable {
            MemorySegment cb = (MemorySegment) createCollider.invokeExact(CUBOID,
                    vec(arena, hx, hy, hz));
            insertWithParent.invokeExact(world,
                    (MemorySegment) colliderBuild.invokeExact(cb), body);
        }

        void box(Arena arena, MemorySegment world, long body,
                 double hx, double hy, double hz) throws Throwable {
            MemorySegment cb = (MemorySegment) createCollider.invokeExact(CUBOID,
                    vec(arena, hx, hy, hz));
            setDensity.invokeExact(cb, 0.0);   // ⟦连杆质量保持原位|the link's mass stays where it is⟧
            insertWithParent.invokeExact(world,
                    (MemorySegment) colliderBuild.invokeExact(cb), body);
        }

        void bone(Arena arena, MemorySegment world, long body,
                  double bx, double by, double bz, double radius) throws Throwable {
            MemorySegment capsule = arena.allocate(CAPSULE);
            capsule.set(C_DOUBLE, 0L, 0.0);
            capsule.set(C_DOUBLE, 8L, 0.0);
            capsule.set(C_DOUBLE, 16L, 0.0);
            capsule.set(C_DOUBLE, 24L, bx);
            capsule.set(C_DOUBLE, 32L, by);
            capsule.set(C_DOUBLE, 40L, bz);
            capsule.set(C_DOUBLE, 48L, radius);
            MemorySegment cb = (MemorySegment) createCapsule.invokeExact(capsule);
            setDensity.invokeExact(cb, 0.0);
            insertWithParent.invokeExact(world,
                    (MemorySegment) colliderBuild.invokeExact(cb), body);
        }
    }

    static MethodHandle down(Linker linker, SymbolLookup lib, String name, FunctionDescriptor fd) {
        return linker.downcallHandle(lib.find(name).orElseThrow(), fd);
    }

    static void requireTrue(MemorySegment bool, String what) {
        if (bool.get(JAVA_BYTE, 0L) == 0) throw new IllegalStateException(what);
    }

    static MemorySegment vec(Arena arena, double x, double y, double z) {
        MemorySegment v = arena.allocate(VEC3);
        v.set(C_DOUBLE, 0L, x);
        v.set(C_DOUBLE, 8L, y);
        v.set(C_DOUBLE, 16L, z);
        return v;
    }

    static MemorySegment bool(Arena arena, boolean value) {
        MemorySegment b = arena.allocate(BOOL);
        b.set(JAVA_BYTE, 0L, (byte) (value ? 1 : 0));
        return b;
    }
}"##;

const RD_S6_MAIN_RUST: &str = r##"// ⟦Rust 宿主的布偶。关节 ID 是 u32，C 连杆句柄|The ragdoll from a Rust host. The articulation id is u32 and a C link handle⟧
// ⟦是 u64；两个哨兵值都是 C 的值（u32::MAX 和 0）。|is u64; both sentinels are the C ones (u32::MAX and 0).⟧
use core::ffi::c_char;

const DYNAMIC: u32 = 0;
const FIXED: u32 = 1;
const CUBOID: u32 = 1;
const REVOLUTE: u32 = 1;
const ANGX: u32 = 3;

#[repr(C)]
#[derive(Clone, Copy)]
struct Bool {
    _0: u8,
}

const BOOL_TRUE: Bool = Bool { _0: 1 };

#[repr(C)]
#[derive(Clone, Copy)]
struct Vec3 {
    x: f64,
    y: f64,
    z: f64,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct Capsule {
    a: Vec3,
    b: Vec3,
    radius: f64,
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
struct JointBuilderHandle {
    _private: [u8; 0],
}

unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn world_step(world: *mut WorldHandle, delta_seconds: f64);
    fn last_error_code() -> u32;
    fn last_error_message() -> *const c_char;

    fn rigid_body_builder_create(status: u32) -> *mut RigidBodyBuilderHandle;
    fn rigid_body_builder_set_translation(
        builder: *mut RigidBodyBuilderHandle,
        translation: Vec3,
    );
    fn rigid_body_builder_build(builder: *mut RigidBodyBuilderHandle) -> *mut RigidBodyMemHandle;
    fn world_insert_rigid_body(world: *mut WorldHandle, built: *mut RigidBodyMemHandle) -> u64;
    fn rigid_body_set_status(
        world: *mut WorldHandle,
        handle: u64,
        status: u32,
        wake_up: Bool,
    ) -> Bool;
    fn rigid_body_apply_impulse(
        world: *mut WorldHandle,
        handle: u64,
        impulse: Vec3,
        wake_up: Bool,
    ) -> Bool;
    fn rigid_body_get_translation_out(
        world: *const WorldHandle,
        handle: u64,
        out_translation: *mut Vec3,
    );

    fn collider_builder_create(
        shape_type: u32,
        shape_data: Vec3,
    ) -> *mut ColliderBuilderHandle;
    fn collider_builder_create_capsule(capsule: Capsule) -> *mut ColliderBuilderHandle;
    fn collider_builder_set_density(builder: *mut ColliderBuilderHandle, density: f64);
    fn collider_builder_build(builder: *mut ColliderBuilderHandle) -> *mut ColliderMemHandle;
    fn world_insert_collider_with_parent(
        world: *mut WorldHandle,
        memory_handle: *mut ColliderMemHandle,
        parent: u64,
    ) -> u64;

    fn articulation_body_create(
        world: *mut WorldHandle,
        base: Vec3,
        dir: Vec3,
        joint_axis: Vec3,
        link_count: u32,
        link_radius: f64,
        link_mass: f64,
        target_angles: *const f64,
        targets_len: u32,
        stiffness: f64,
        damping: f64,
    ) -> u32;
    fn articulation_body_link_handle(world: *const WorldHandle, id: u32, link_index: u32) -> u64;
    fn articulation_body_link_count(world: *const WorldHandle, id: u32) -> u32;

    fn joint_builder_create(
        joint_type: u32,
        axis_or_primary: Vec3,
        b: f64,
        c: f64,
    ) -> *mut JointBuilderHandle;
    fn joint_builder_set_contacts_enabled(builder: *mut JointBuilderHandle, enabled: Bool);
    fn joint_builder_set_local_anchor1(builder: *mut JointBuilderHandle, anchor: Vec3);
    fn joint_builder_set_local_anchor2(builder: *mut JointBuilderHandle, anchor: Vec3);
    fn world_insert_multibody_joint(
        world: *mut WorldHandle,
        body1: u64,
        body2: u64,
        builder: *mut JointBuilderHandle,
        wake_up: Bool,
    ) -> u64;
    fn world_multibody_joint_set_max_force(
        world: *mut WorldHandle,
        handle: u64,
        axis: u32,
        max_force: f64,
    ) -> Bool;
}

unsafe fn link(world: *const WorldHandle, id: u32, index: u32) -> u64 {
    let body = articulation_body_link_handle(world, id, index);
    if body == 0 {
        panic!("link {}", index);
    }
    body
}

unsafe fn chain(
    world: *mut WorldHandle,
    bx: f64,
    by: f64,
    bz: f64,
    dx: f64,
    dy: f64,
    dz: f64,
    ax: f64,
    ay: f64,
    az: f64,
    links: u32,
    radius: f64,
    mass: f64,
    pose: &[f64],
) -> u32 {
    let id = articulation_body_create(
        world,
        Vec3 { x: bx, y: by, z: bz },
        Vec3 { x: dx, y: dy, z: dz },
        Vec3 { x: ax, y: ay, z: az },
        links,
        radius,
        mass,
        pose.as_ptr(),
        pose.len() as u32,
        2500.0, // ⟦所有关节共用的那一个增益|the one gain every joint shares⟧
        0.0,    // ⟦阻尼：由 C 调用检查，JNI 不传递|damping: checked by the C call, not forwarded by JNI⟧
    );
    if id == u32::MAX {
        panic!("articulation");
    }
    id
}

unsafe fn stitch(
    world: *mut WorldHandle,
    parent: u64,
    root: u64,
    axis: Vec3,
    anchor: Vec3,
) -> u64 {
    let jb = joint_builder_create(REVOLUTE, axis, 0.0, 0.0);
    joint_builder_set_contacts_enabled(jb, Bool { _0: 0 });
    joint_builder_set_local_anchor1(jb, anchor);
    joint_builder_set_local_anchor2(
        jb,
        Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        },
    );
    let joint = world_insert_multibody_joint(world, parent, root, jb, BOOL_TRUE);
    if joint == 0 {
        panic!("stitch");
    }
    joint
}

unsafe fn cuboid(world: *mut WorldHandle, body: u64, hx: f64, hy: f64, hz: f64) {
    let cb = collider_builder_create(CUBOID, Vec3 { x: hx, y: hy, z: hz });
    world_insert_collider_with_parent(world, collider_builder_build(cb), body);
}

unsafe fn boxed(world: *mut WorldHandle, body: u64, hx: f64, hy: f64, hz: f64) {
    let cb = collider_builder_create(CUBOID, Vec3 { x: hx, y: hy, z: hz });
    collider_builder_set_density(cb, 0.0); // ⟦连杆质量保持原位|the link's mass stays where it is⟧
    world_insert_collider_with_parent(world, collider_builder_build(cb), body);
}

unsafe fn bone(world: *mut WorldHandle, body: u64, bx: f64, by: f64, bz: f64, radius: f64) {
    let cb = collider_builder_create_capsule(Capsule {
        a: Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        },
        b: Vec3 { x: bx, y: by, z: bz },
        radius,
    });
    collider_builder_set_density(cb, 0.0);
    world_insert_collider_with_parent(world, collider_builder_build(cb), body);
}

fn main() {
    unsafe {
        let world = world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        });
        if world.is_null() {
            let why = core::ffi::CStr::from_ptr(last_error_message());
            eprintln!("world: {}", why.to_string_lossy());
            return;
        }

        // ⟦楼梯：y 0 处的平台和五级台阶，每级低 30 cm。|The flight: a landing at y 0 and five slabs, each 30 cm lower.⟧
        let lb = rigid_body_builder_create(FIXED);
        rigid_body_builder_set_translation(
            lb,
            Vec3 {
                x: 0.0,
                y: -0.15,
                z: 0.0,
            },
        );
        let landing = world_insert_rigid_body(world, rigid_body_builder_build(lb));
        cuboid(world, landing, 1.0, 0.15, 0.6);
        for i in 0..5 {
            let sb = rigid_body_builder_create(FIXED);
            rigid_body_builder_set_translation(
                sb,
                Vec3 {
                    x: 0.0,
                    y: -0.45 - 0.3 * i as f64,
                    z: 0.85 + 0.5 * i as f64,
                },
            );
            let slab = world_insert_rigid_body(world, rigid_body_builder_build(sb));
            cuboid(world, slab, 1.0, 0.15, 0.25);
        }

        // ⟦玩偶：躯干加两条手臂和两条腿，在根部固定。|The doll: torso plus two arms and two legs, pinned at their roots.⟧
        let torso_pose = [0.0, 0.0];
        let arm_r_pose = [-0.30, -0.20];
        let arm_l_pose = [0.30, 0.20];
        let leg_r_pose = [0.10, -0.05];
        let leg_l_pose = [-0.10, 0.05];

        let torso = chain(
            world, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0, 3, 0.18, 8.0, &torso_pose,
        );
        let arm_r = chain(
            world, 0.18, 1.36, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 3, 0.12, 3.0, &arm_r_pose,
        );
        let arm_l = chain(
            world, -0.18, 1.36, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 3, 0.12, 3.0, &arm_l_pose,
        );
        let leg_r = chain(
            world, 0.16, 0.82, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 3, 0.13, 3.0, &leg_r_pose,
        );
        let leg_l = chain(
            world, -0.16, 0.82, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 3, 0.13, 3.0, &leg_l_pose,
        );

        let pelvis = link(world, torso, 0);
        let chest = link(world, torso, 1);

        // ⟦手臂在胸部绕 +z 铰接，腿在骨盆下方绕 +x 铰接。|Arms hinge about +z at the chest, legs about +x under the pelvis.⟧
        let stitch_joints = [
            stitch(
                world,
                chest,
                link(world, arm_r, 0),
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 1.0,
                },
                Vec3 {
                    x: 0.18,
                    y: 0.0,
                    z: 0.0,
                },
            ),
            stitch(
                world,
                chest,
                link(world, arm_l, 0),
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 1.0,
                },
                Vec3 {
                    x: -0.18,
                    y: 0.0,
                    z: 0.0,
                },
            ),
            stitch(
                world,
                pelvis,
                link(world, leg_r, 0),
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 0.16,
                    y: -0.18,
                    z: 0.0,
                },
            ),
            stitch(
                world,
                pelvis,
                link(world, leg_l, 0),
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3 {
                    x: -0.16,
                    y: -0.18,
                    z: 0.0,
                },
            ),
        ];

        // ⟦每个关节都固定了其根部；缝合后的根部必须是动态的。|Every articulation fixed its root; a stitched root must be dynamic.⟧
        let roots = [
            link(world, arm_r, 0),
            link(world, arm_l, 0),
            link(world, leg_r, 0),
            link(world, leg_l, 0),
        ];
        for root in roots {
            if rigid_body_set_status(world, root, DYNAMIC, BOOL_TRUE)._0 == 0 {
                panic!("root");
            }
        }

        // ⟦形状：骨盆上的盒子，每个肢体连杆一根骨，脊柱上一根骨。|Shapes: a box on the pelvis, one bone per limb link, one up the spine.⟧
        boxed(world, pelvis, 0.20, 0.14, 0.14);
        bone(world, chest, 0.0, 0.36, 0.0, 0.18);
        for i in 0..3 {
            bone(world, link(world, arm_r, i), 0.24, 0.0, 0.0, 0.12);
            bone(world, link(world, arm_l, i), -0.24, 0.0, 0.0, 0.12);
            bone(world, link(world, leg_r, i), 0.0, -0.26, 0.0, 0.13);
            bone(world, link(world, leg_l, i), 0.0, -0.26, 0.0, 0.13);
        }

        // ⟦三秒站立姿态，让伺服稳定下来。|Three seconds of standing pose so the servos settle.⟧
        for _ in 0..180 {
            world_step(world, 1.0 / 60.0);
        }

        // ⟦瘫软：在伺服所在的角轴上把每个伺服的上限设为零力。|Go limp: cap every servo at zero force on the angular axis it lives on.⟧
        for id in [torso, arm_r, arm_l, leg_r, leg_l] {
            let count = articulation_body_link_count(world, id);
            for i in 1..count {
                if world_multibody_joint_set_max_force(world, link(world, id, i), ANGX, 0.0)._0 == 0
                {
                    panic!("cut");
                }
            }
        }
        for joint in stitch_joints {
            if world_multibody_joint_set_max_force(world, joint, ANGX, 0.0)._0 == 0 {
                panic!("cut stitch");
            }
        }

        // ⟦解除骨盆固定：多体根在下一步变成自由关节。|Unpin the pelvis: the multibody root turns into a free joint next step.⟧
        if rigid_body_set_status(world, pelvis, DYNAMIC, BOOL_TRUE)._0 == 0 {
            panic!("release");
        }
        rigid_body_apply_impulse(
            world,
            chest,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 30.0,
            },
            BOOL_TRUE,
        );

        // ⟦沿楼梯下行十秒，每两秒打印骨盆。|Ten seconds down the flight, the pelvis printed every two.⟧
        let mut p = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        for s in 1..=600 {
            world_step(world, 1.0 / 60.0);
            if last_error_code() != 0 {
                panic!("step {}", s);
            }
            if s % 120 != 0 {
                continue;
            }
            rigid_body_get_translation_out(world, pelvis, &mut p);
            println!(
                "t {:4.1} s  pelvis x {:6.2}  y {:6.2}  z {:6.2}",
                s as f64 / 60.0,
                p.x,
                p.y,
                p.z
            );
        }

        world_destroy(world);
    }
}
// ⟦构建：cargo build --release -p mps-jni|build: cargo build --release -p mps-jni⟧
//        ⟦rustc ragdoll.rs --edition 2024 -L target/release -lmps|rustc ragdoll.rs --edition 2024 -L target/release -lmps⟧"##;

/// Ragdoll tutorial — one articulation call per chain, joints stitched into a
/// tree, a balance pose driven by targets, then limp joints and a released root.
///
/// The prose lives in `i18n/locales/*.ftl` (`rd-*`); the code lives in the
/// constants above so the i18n pipeline can never mangle a snippet. Every C name
/// is one the generated header declares and every Java name is one the published
/// `MPSNative` class declares.
pub fn RagdollTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-ragdoll", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("rd-tag") } }
                h1 { class: "page-title", { t!("rd-title") } }
                p { class: "page-desc", { t!("rd-desc") } }
            }
            div { class: "page-index", "T·13" }
        }

            // ── Intro ────────────────────────────────────────────────────
            div { class: "section-card",
                p { class: "p-lead", { t!("rd-intro") } }
            }

            // ── 1. What one call creates ────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rd-s1-title") } }
                p { class: "p-lead", { t!("rd-s1-p1") } }
                p { class: "p-muted", { t!("rd-s1-p2") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("rd-s1-tab1-h1") } }
                            th { { t!("rd-s1-tab1-h2") } }
                            th { { t!("rd-s1-tab1-h3") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("rd-s1-tab1-r1c1") } }
                                td { { t!("rd-s1-tab1-r1c2") } }
                                td { { t!("rd-s1-tab1-r1c3") } }
                            }
                            tr {
                                td { { t!("rd-s1-tab1-r2c1") } }
                                td { { t!("rd-s1-tab1-r2c2") } }
                                td { { t!("rd-s1-tab1-r2c3") } }
                            }
                            tr {
                                td { { t!("rd-s1-tab1-r3c1") } }
                                td { { t!("rd-s1-tab1-r3c2") } }
                                td { { t!("rd-s1-tab1-r3c3") } }
                            }
                            tr {
                                td { { t!("rd-s1-tab1-r4c1") } }
                                td { { t!("rd-s1-tab1-r4c2") } }
                                td { { t!("rd-s1-tab1-r4c3") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("rd-s1-p3") } }
                p { class: "p-muted", { t!("rd-s1-p4") } }
            }

            // ── 2. Five chains, one tree ────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rd-s2-title") } }
                p { class: "p-lead", { t!("rd-s2-p1") } }
                p { class: "p-muted", { t!("rd-s2-p2") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(RD_S2_C1) } } }
                }
                p { class: "p-muted", { t!("rd-s2-p3") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(RD_S2_C2) } } }
                }
                p { class: "p-muted", { t!("rd-s2-p4") } }
                p { class: "p-muted", { t!("rd-s2-p5") } }
            }

            // ── 3. The balance pose ─────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rd-s3-title") } }
                p { class: "p-lead", { t!("rd-s3-p1") } }
                p { class: "p-muted", { t!("rd-s3-p2") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(RD_S3_C1) } } }
                }
                p { class: "p-muted", { t!("rd-s3-p3") } }
                p { class: "p-muted", { t!("rd-s3-p4") } }
                p { class: "p-muted", { t!("rd-s3-p5") } }
            }

            // ── 4. Reading back and dressing the links ──────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rd-s4-title") } }
                p { class: "p-lead", { t!("rd-s4-p1") } }
                p { class: "p-muted", { t!("rd-s4-p2") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(RD_S4_C1) } } }
                }
                p { class: "p-muted", { t!("rd-s4-p3") } }
                p { class: "p-muted", { t!("rd-s4-p4") } }
                p { class: "p-muted", { t!("rd-s4-p5") } }
            }

            // ── 5. Letting go ───────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rd-s5-title") } }
                p { class: "p-lead", { t!("rd-s5-p1") } }
                p { class: "p-muted", { t!("rd-s5-p2") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(RD_S5_C1) } } }
                }
                p { class: "p-muted", { t!("rd-s5-p3") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("rd-s5-tab2-h1") } }
                            th { { t!("rd-s5-tab2-h2") } }
                            th { { t!("rd-s5-tab2-h3") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("rd-s5-tab2-r1c1") } }
                                td { { t!("rd-s5-tab2-r1c2") } }
                                td { { t!("rd-s5-tab2-r1c3") } }
                            }
                            tr {
                                td { { t!("rd-s5-tab2-r2c1") } }
                                td { { t!("rd-s5-tab2-r2c2") } }
                                td { { t!("rd-s5-tab2-r2c3") } }
                            }
                            tr {
                                td { { t!("rd-s5-tab2-r3c1") } }
                                td { { t!("rd-s5-tab2-r3c2") } }
                                td { { t!("rd-s5-tab2-r3c3") } }
                            }
                            tr {
                                td { { t!("rd-s5-tab2-r4c1") } }
                                td { { t!("rd-s5-tab2-r4c2") } }
                                td { { t!("rd-s5-tab2-r4c3") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("rd-s5-p4") } }
                p { class: "p-muted", { t!("rd-s5-p5") } }
            }

            // ── 6. The complete scene ───────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rd-s6-title") } }
                p { class: "p-lead", { t!("rd-s6-p1") } }
                p { class: "p-muted", { t!("rd-s6-p2") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(RD_S6_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(RD_S6_C1) } } }
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(RD_S6_MAIN_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(RD_S6_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("rd-s6-p3") } }
                p { class: "p-muted", { t!("rd-s6-p4") } }
            }

        }
    }
}
