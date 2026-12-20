use dioxus::prelude::*;
use dioxus_i18n::t;

// The snippets stay in module-level constants: a literal inside `rsx!` is parsed
// as a format string, so a brace in Java would start an interpolation. Every
// symbol below is a published entry of the C header and of its JNI surface, and
// every number in the prose follows from `mps_formula::disasters` with the
// parameters the page registers (max_wind 80, core_radius 60, top_height 1500,
// translation 4 m/s east, updraft_fraction 0.35, air density 1.225 kg/m³).

const TD_SCENE: &str = r##"// ⟦碎片场及其龙卷风：五个环上的松散箱子，一个源。|The debris field and its tornado: loose boxes on five rings, one source.⟧
long world = worldCreate(0, -9.81, 0);

// ⟦地面平板：300 x 300 m，顶面位于 y = 0，自身没有事件位|Ground slab: 300 x 300 m, top face at y = 0, no event bits of its own⟧
long ground = worldInsertRigidBody(world, rigidBodyBuilderBuild(rigidBodyBuilderCreate(1))); // ⟦BodyStatus_Fixed|BodyStatus_Fixed⟧
worldInsertColliderWithParent(world,
        colliderBuilderBuild(colliderBuilderCreateObb(0, -0.5, 0, 150, 0.5, 150, 0, 0, 0, 1)),
        ground);

// ⟦40 个 0.6 m 的动态箱子：五个半径各八个位置，因此一个环|40 dynamic boxes of 0.6 m: eight positions on each of five radii, so one ring⟧
// ⟦位于核心内，一个位于核心边缘，三个采样 1/r 尾部。|is inside the core, one sits on the core edge and three sample the 1/r tail.⟧
// ⟦每个碰撞体都带有 0x1 = ActiveEvents::COLLISION_EVENTS，正是它|Every collider carries 0x1 = ActiveEvents::COLLISION_EVENTS, which is what⟧
// ⟦使其接触在事件环上可见。|makes its contacts visible on the event ring.⟧
double[] ring = { 15.0, 30.0, 60.0, 90.0, 150.0 };
long[] debris = new long[40];
for (int i = 0; i < 40; i++) {
    double r = ring[i / 8];
    double a = (i % 8) * Math.PI / 4.0;
    long builder = rigidBodyBuilderCreate(0);                            // ⟦BodyStatus_Dynamic|BodyStatus_Dynamic⟧
    rigidBodyBuilderSetTranslation(builder, r * Math.cos(a), 0.3, r * Math.sin(a));
    long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
    long collider = colliderBuilderCreateObb(0, 0, 0, 0.3, 0.3, 0.3, 0, 0, 0, 1);
    colliderBuilderSetActiveEvents(collider, 1);                         // ⟦COLLISION_EVENTS|COLLISION_EVENTS⟧
    worldInsertColliderWithParent(world, colliderBuilderBuild(collider), body);
    debris[i] = body;
}

// ⟦一个龙卷风：穿过原点的竖直轴，60 m 核心边缘处 80 m/s，|One tornado: vertical axis through the origin, 80 m/s at the 60 m core edge,⟧
// ⟦1.5 km 的漏斗，向东漂移。底部位于广场下方 750 m，|1.5 km of funnel, drifting east. The base sits 750 m below the plaza on⟧
// ⟦这是有意为之：高度从底部测量，上升气流是该高度的正弦函数，|purpose: height is measured from the base and the updraft is a sine of that⟧
// ⟦因此这会把碎片场放在垂直风峰值处。|height, so this puts the debris field where the vertical wind peaks.⟧
MemorySegment outId = arena.allocate(4);                                 // ⟦u32 输出|u32 out⟧
if (disasterAddTornado(world,
        0, -750, 0,          // ⟦底部|base⟧
        80.0, 60.0,          // ⟦maxWind (m/s), coreRadius (m)|maxWind (m/s), coreRadius (m)⟧
        1_500.0,             // ⟦topHeight (m)：在广场上方 750 m 以内保持满强度|topHeight (m): full strength up to 750 m above the plaza⟧
        4.0, 0, 0,           // ⟦translation (m/s)|translation (m/s)⟧
        1.0, 0.35,           // ⟦spin：+1 逆时针，updraft：maxWind 的 35 %|spin: +1 counter-clockwise, updraft: 35 % of maxWind⟧
        outId.address()) != 0)
    throw new IllegalStateException("tornado: " + abiLastErrorCode());
long tornadoId = outId.get(ValueLayout.JAVA_INT, 0);"##;

const TD_RANKINE: &str = r##"// ⟦在地面（底部上方 750 m）处对照廓线测量场。|Measure the field against the profile, at the ground (750 m above the base).⟧
MemorySegment wind = arena.allocate(24);   // ⟦输出：3 个 f64（m/s）|out: 3 x f64 (m/s)⟧
MemorySegment drop = arena.allocate(8);    // ⟦输出：f64（Pa）|out: f64 (Pa)⟧

double[] radii = { 0.0, 15.0, 30.0, 60.0, 120.0, 240.0, 1200.0 };
for (double r : radii) {
    if (disasterSampleWind(world, r, 0, 0, wind.address()) != 0)
        throw new IllegalStateException("wind: " + abiLastErrorCode());
    // ⟦每个采样都加上了平移量，因此比较前先减去它。|The translation is added to every sample, so remove it before comparing.⟧
    // ⟦龙卷风没有径向分量，因此剩下的就是切向风。|The tornado has no radial part, so what is left is the tangential wind.⟧
    double wx = wind.get(ValueLayout.JAVA_DOUBLE, 0) - 4.0;
    double wz = wind.get(ValueLayout.JAVA_DOUBLE, 16);
    double measured = Math.hypot(wx, wz);
    double rankine  = 80.0 * (r <= 60.0 ? r / 60.0 : 60.0 / Math.max(r, 1.0e-9));
    System.out.printf("r=%7.1f m  measured=%7.2f  rankine=%7.2f m/s%n", r, measured, rankine);
}

// ⟦核心边缘处的垂直结构：满强度，然后线性衰减。|The vertical structure at the core edge: full strength, then a linear fade.⟧
for (double y : new double[] { 0.0, 375.0, 750.0, 1500.0, 2250.0, 2251.0 }) {
    if (disasterSampleWind(world, 60, y, 0, wind.address()) != 0)
        throw new IllegalStateException("wind: " + abiLastErrorCode());
    double tangent = Math.hypot(wind.get(ValueLayout.JAVA_DOUBLE, 0) - 4.0,
                                wind.get(ValueLayout.JAVA_DOUBLE, 16));
    double updraft = wind.get(ValueLayout.JAVA_DOUBLE, 8);
    if (disasterSamplePressureDrop(world, 60, y, 0, 1.225, drop.address()) != 0)
        throw new IllegalStateException("pressure: " + abiLastErrorCode());
    System.out.printf("y=%6.0f m  tangent=%6.2f  updraft=%6.2f m/s  deficit=%7.1f Pa%n",
            y, tangent, updraft, drop.get(ValueLayout.JAVA_DOUBLE, 0));
}"##;

const TD_OUT: &str = r##"r=    0.0 m  measured=   0.00  rankine=   0.00 m/s
r=   15.0 m  measured=  20.00  rankine=  20.00 m/s
r=   30.0 m  measured=  40.00  rankine=  40.00 m/s
r=   60.0 m  measured=  80.00  rankine=  80.00 m/s
r=  120.0 m  measured=  40.00  rankine=  40.00 m/s
r=  240.0 m  measured=  20.00  rankine=  20.00 m/s
r= 1200.0 m  measured=   4.00  rankine=   4.00 m/s
y=     0 m  tangent= 80.00  updraft= 28.00 m/s  deficit= 3920.0 Pa
y=   375 m  tangent= 80.00  updraft= 19.80 m/s  deficit= 3920.0 Pa
y=   750 m  tangent= 80.00  updraft=  0.00 m/s  deficit= 3920.0 Pa
y=  1500 m  tangent= 40.00  updraft=  0.00 m/s  deficit= 3920.0 Pa
y=  2250 m  tangent=  0.00  updraft=  0.00 m/s  deficit= 3920.0 Pa
y=  2251 m  tangent=  0.00  updraft=  0.00 m/s  deficit=    0.0 Pa"##;

const TD_FRAME: &str = r##"// ⟦按固定顺序排列的一帧：推进、采样、施加、步进、读取接触。|One frame in the fixed order: advance, sample, apply, step, read the contacts.⟧
if (!worldInitCollisionEventRing(world, 4_096))       // ⟦一次，在第一步之前|once, before the first step⟧
    throw new IllegalStateException("ring: " + abiLastErrorCode());

MemorySegment events  = arena.allocate(32L * 1_024);  // ⟦CollisionEventRecord = 32 B|CollisionEventRecord = 32 B⟧
MemorySegment bodies  = arena.allocate(4);            // ⟦u32 输出|u32 out⟧
MemorySegment hail    = arena.allocate(4);            // ⟦u32 输出|u32 out⟧
MemorySegment windNow = arena.allocate(24);
double dt = 1.0 / 60.0;
long impacts = 0;

for (int f = 0; f < 900; f++) {
    if (disasterAdvance(world, dt) != 0)                  // ⟦1) 底部随其平移移动|1) the base moves with its translation⟧
        throw new IllegalStateException("advance: " + abiLastErrorCode());

    if (disasterSampleWind(world, 60, 0, 0, windNow.address()) != 0)   // ⟦2) 只读|2) read-only⟧
        throw new IllegalStateException("wind: " + abiLastErrorCode());

    if (disasterApplyForces(world,                        // ⟦3) 每个刚体本步一个力|3) one force per body for this step⟧
            1.225,   // ⟦空气密度（kg/m3）；0 也表示 ISA 默认值|air density (kg/m3); 0 also means the ISA default⟧
            1.0,     // ⟦阻力系数|drag coefficient⟧
            0.36,    // ⟦参考面积（m2）：0.6 m 箱子的一个面，所有刚体使用同一个值|reference area (m2): one face of a 0.6 m box, one value for every body⟧
            dt,
            1,       // ⟦wakeUp：1 也会作用于休眠刚体|wakeUp: 1 also feeds sleeping bodies⟧
            bodies.address(), hail.address()) != 0)
        throw new IllegalStateException("apply: " + abiLastErrorCode());

    worldStep(world, dt);                                 // ⟦4) 积分，然后清除力|4) integrate, then clear the force⟧

    int n = worldDrainCollisionEventRing(world, events.address(), 1_024);   // ⟦5) 本步的接触|5) this step's contacts⟧
    for (int i = 0; i < n; i++) {
        long base = i * 32L;
        if (events.get(ValueLayout.JAVA_BYTE, base) != 0              // ⟦已开始|started⟧
                && events.get(ValueLayout.JAVA_BYTE, base + 24) == 0) // ⟦不是传感器|not a sensor⟧
            impacts++;
    }

    if (f % 60 == 0)
        System.out.printf("t=%5.1f s  windBodies=%4d  hailImpacts=%d  debrisImpacts=%d%n",
                f * dt,
                bodies.get(ValueLayout.JAVA_INT, 0),
                hail.get(ValueLayout.JAVA_INT, 0),
                impacts);
}"##;

const TD_GRAIN: &str = r##"// ⟦床层：一个 DEM 颗粒体，放在 x = 40 m 的上升气流峰值处。|The bed: one DEM granular body, placed on the updraft peak at x = 40 m.⟧
long id = softGranularCreate(world,
        0, -9.81, 0,         // ⟦每颗粒的加速度|acceleration of every grain⟧
        0.05,                // ⟦particle_radius（m），会校验但不存储|particle_radius (m), validated and not stored⟧
        900.0,               // ⟦normal_stiffness (N/m)|normal_stiffness (N/m)⟧
        0.6,                 // ⟦normal_damping (N*s/m)|normal_damping (N*s/m)⟧
        0.65,                // ⟦摩擦，库仑上限|friction, the Coulomb cap⟧
        0.35);               // ⟦tangential_damping，0..1|tangential_damping, 0..1⟧
if (id < 0) throw new IllegalStateException("granularCreate: " + abiLastErrorCode());
int bed = (int) id;          // ⟦其他所有颗粒入口都接收 int 类型的 ID|every other granular entry takes an int id⟧

// ⟦800 颗粒：20 x 20 列、每列两个，在 x = 40 m 附近以 0.11 m 间距排列|800 grains: 20 x 20 columns of two, packed at 0.11 m around x = 40 m⟧
for (int ix = 0; ix < 20; ix++)
    for (int iz = 0; iz < 20; iz++)
        for (int iy = 0; iy < 2; iy++)
            if (softGranularAddParticle(world, bed,
                    40.0 - 1.045 + ix * 0.11, 0.05 + iy * 0.11, -1.045 + iz * 0.11,
                    0, 0, 0,           // ⟦静止|at rest⟧
                    0.002,             // ⟦质量（kg）|mass (kg)⟧
                    0.05) < 0)         // ⟦半径（m）|radius (m)⟧
                throw new IllegalStateException("grain: " + abiLastErrorCode());

// ⟦让床层进入风中的耦合：每颗粒一个动态代理球。|The coupling that puts the bed in the wind: one dynamic proxy ball per grain.⟧
// ⟦没有这个调用，颗粒云只服从自身重力和斥力，因为|Without this call the cloud only obeys its own gravity and repulsion, because⟧
// ⟦disasterApplyForces 遍历刚体，而颗粒体不是其中之一。|disasterApplyForces walks rigid bodies and a granular body is not one of them.⟧
if (!softGranularEnableCollision(world, bed, 0.05, 1))
    throw new IllegalStateException("coupling: " + abiLastErrorCode());"##;

const TD_ALL: &str = r##"// ⟦完整场景：一个龙卷风下的碎片场和颗粒床。|Complete scene: a debris field and a granular bed under one tornado.⟧
// ⟦与配方页相同的导入：java.lang.foreign.Arena、MemorySegment、|Same imports as the recipes page: java.lang.foreign.Arena, MemorySegment,⟧
// ⟦ValueLayout，以及 MPSNative 的静态导入。|ValueLayout, and the static import of MPSNative.⟧
public static void main(String[] args) {
    System.load(args[0]);                                  // ⟦libmps.so / mps.dll / libmps.dylib|libmps.so / mps.dll / libmps.dylib⟧

    long world = worldCreate(0, -9.81, 0);

    // ⟦1. 地面：300 x 300 m，顶面位于 y = 0|1. Ground: 300 x 300 m, top face at y = 0⟧
    long ground = worldInsertRigidBody(world, rigidBodyBuilderBuild(rigidBodyBuilderCreate(1)));
    worldInsertColliderWithParent(world,
            colliderBuilderBuild(colliderBuilderCreateObb(0, -0.5, 0, 150, 0.5, 150, 0, 0, 0, 1)),
            ground);

    // ⟦2. 五个环上的四十个箱子，每个碰撞体都带有 COLLISION_EVENTS|2. Forty boxes on five rings, each collider carrying COLLISION_EVENTS⟧
    double[] ring = { 15.0, 30.0, 60.0, 90.0, 150.0 };
    long[] debris = new long[40];
    for (int i = 0; i < 40; i++) {
        double r = ring[i / 8];
        double a = (i % 8) * Math.PI / 4.0;
        long builder = rigidBodyBuilderCreate(0);
        rigidBodyBuilderSetTranslation(builder, r * Math.cos(a), 0.3, r * Math.sin(a));
        long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
        long collider = colliderBuilderCreateObb(0, 0, 0, 0.3, 0.3, 0.3, 0, 0, 0, 1);
        colliderBuilderSetActiveEvents(collider, 1);
        worldInsertColliderWithParent(world, colliderBuilderBuild(collider), body);
        debris[i] = body;
    }

    // ⟦3. 颗粒床，然后是它的代理耦合|3. The granular bed, then its proxy coupling⟧
    long id = softGranularCreate(world, 0, -9.81, 0, 0.05, 900.0, 0.6, 0.65, 0.35);
    if (id < 0) throw new IllegalStateException("granularCreate: " + abiLastErrorCode());
    int bed = (int) id;
    for (int ix = 0; ix < 20; ix++)
        for (int iz = 0; iz < 20; iz++)
            for (int iy = 0; iy < 2; iy++)
                if (softGranularAddParticle(world, bed,
                        40.0 - 1.045 + ix * 0.11, 0.05 + iy * 0.11, -1.045 + iz * 0.11,
                        0, 0, 0, 0.002, 0.05) < 0)
                    throw new IllegalStateException("grain: " + abiLastErrorCode());
    if (!softGranularEnableCollision(world, bed, 0.05, 1))
        throw new IllegalStateException("coupling: " + abiLastErrorCode());

    try (Arena arena = Arena.ofConfined()) {
        // ⟦4. 龙卷风，底部下移 750 m，使碎片位于上升气流峰值处|4. The tornado, base 750 m down so the debris sits on the updraft peak⟧
        MemorySegment outId = arena.allocate(4);
        if (disasterAddTornado(world, 0, -750, 0, 80.0, 60.0, 1_500.0,
                4.0, 0, 0, 1.0, 0.35, outId.address()) != 0)
            throw new IllegalStateException("tornado: " + abiLastErrorCode());
        long tornadoId = outId.get(ValueLayout.JAVA_INT, 0);

        // ⟦5. 帧：推进、施加、步进、统计接触|5. The frame: advance, apply, step, count the contacts⟧
        if (!worldInitCollisionEventRing(world, 4_096))
            throw new IllegalStateException("ring: " + abiLastErrorCode());
        MemorySegment events = arena.allocate(32L * 1_024);
        MemorySegment bodies = arena.allocate(4);
        MemorySegment hail   = arena.allocate(4);
        MemorySegment wind   = arena.allocate(24);
        MemorySegment pose   = arena.allocate(24);
        MemorySegment vel    = arena.allocate(24);
        double dt = 1.0 / 60.0;
        long impacts = 0;

        for (int f = 0; f < 900; f++) {
            if (disasterAdvance(world, dt) != 0)
                throw new IllegalStateException("advance: " + abiLastErrorCode());
            if (disasterApplyForces(world, 1.225, 1.0, 0.36, dt, 1,
                    bodies.address(), hail.address()) != 0)
                throw new IllegalStateException("apply: " + abiLastErrorCode());
            worldStep(world, dt);

            int n = worldDrainCollisionEventRing(world, events.address(), 1_024);
            for (int i = 0; i < n; i++)
                if (events.get(ValueLayout.JAVA_BYTE, i * 32L) != 0
                        && events.get(ValueLayout.JAVA_BYTE, i * 32L + 24) == 0)
                    impacts++;

            if (f % 60 == 0) {
                rigidBodyGetTranslationOut(world, debris[0], pose.address());
                rigidBodyGetLinvelOut(world, debris[0], vel.address());
                disasterSampleWind(world, 60, 0, 0, wind.address());
                System.out.printf("t=%5.1f s bodies=%4d hail=%d impacts=%5d "
                                + "box0 y=%7.2f vy=%6.2f wind=%5.1f m/s grains=%d%n",
                        f * dt,
                        bodies.get(ValueLayout.JAVA_INT, 0),
                        hail.get(ValueLayout.JAVA_INT, 0),
                        impacts,
                        pose.get(ValueLayout.JAVA_DOUBLE, 8),
                        vel.get(ValueLayout.JAVA_DOUBLE, 8),
                        Math.hypot(wind.get(ValueLayout.JAVA_DOUBLE, 0) - 4.0,
                                   wind.get(ValueLayout.JAVA_DOUBLE, 16)),
                        softGranularParticleCount(world, bed));
            }
        }

        // ⟦6. 拆除：按 ID 移除源，然后销毁世界|6. Tear down: the source by its id, then the world⟧
        if (disasterRemove(world, tornadoId) != 0)
            throw new IllegalStateException("remove: " + abiLastErrorCode());
        System.out.printf("total debris impacts: %d%n", impacts);
    } finally {
        worldDestroy(world);
    }
}"##;

const TD_ALL_C: &str = r##"/* ⟦tornado.c -- 一个涡旋下的四十个箱子和 800 颗粒床。|tornado.c -- forty boxes and an 800-grain bed under one vortex.⟧
   ⟦构建：cc tornado.c -I crates/mps-core/include -L target/release -lmps -lm|Build: cc tornado.c -I crates/mps-core/include -L target/release -lmps -lm⟧ */
#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "rigid_body.h"

#define DT (1.0 / 60.0)
#define PI 3.14159265358979323846

int main(void) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    RigidBodyHandleRaw debris[40];
    uint32_t tornado_id = 0, bed = 0;
    uint32_t bodies = 0, hail = 0;
    struct CollisionEventRecord events[1024];
    struct Vec3 wind, pose, vel;
    long impacts = 0;

    if (world == NULL) goto fail;

    /* ⟦1. 地面：300 x 300 m，顶面位于 y = 0。|1. Ground: 300 x 300 m, top face at y = 0.⟧ */
    RigidBodyHandleRaw ground =
        world_insert_rigid_body(world, rigid_body_builder_build(rigid_body_builder_create(1)));
    struct Obb slab = { { 0.0, -0.5, 0.0 }, { 150.0, 0.5, 150.0 }, { 0.0, 0.0, 0.0, 1.0 } };
    world_insert_collider_with_parent(
        world, collider_builder_build(collider_builder_create_obb(slab)), ground);

    /* ⟦2. 五个环上的四十个箱子，每个碰撞体都带有 COLLISION_EVENTS。|2. Forty boxes on five rings, each collider carrying COLLISION_EVENTS.⟧ */
    const double ring[5] = { 15.0, 30.0, 60.0, 90.0, 150.0 };
    for (int i = 0; i < 40; i++) {
        double r = ring[i / 8];
        double a = (i % 8) * PI / 4.0;
        struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(0);
        rigid_body_builder_set_translation(
            builder, (struct Vec3){ r * cos(a), 0.3, r * sin(a) });
        debris[i] = world_insert_rigid_body(world, rigid_body_builder_build(builder));

        struct ColliderBuilderHandle *collider = collider_builder_create_obb(
            (struct Obb){ { 0.0, 0.0, 0.0 }, { 0.3, 0.3, 0.3 }, { 0.0, 0.0, 0.0, 1.0 } });
        collider_builder_set_active_events(collider, 1);
        world_insert_collider_with_parent(world, collider_builder_build(collider), debris[i]);
    }

    /* ⟦3. 颗粒床，然后是它的代理耦合。|3. The granular bed, then its proxy coupling.⟧ */
    bed = granular_create(world, (struct Vec3){ 0.0, -9.81, 0.0 },
                          0.05, 900.0, 0.6, 0.65, 0.35);
    if (bed == UINT32_MAX) goto fail;
    for (int ix = 0; ix < 20; ix++)
        for (int iz = 0; iz < 20; iz++)
            for (int iy = 0; iy < 2; iy++)
                if (granular_add_particle(world, bed,
                                          40.0 - 1.045 + ix * 0.11, 0.05 + iy * 0.11,
                                          -1.045 + iz * 0.11,
                                          0.0, 0.0, 0.0, 0.002, 0.05) == UINT32_MAX)
                    goto fail;
    if (!granular_enable_collision(world, bed, 0.05, Bool_TRUE)._0) goto fail;

    /* ⟦4. 龙卷风，底部下移 750 m，使碎片位于上升气流峰值处。|4. The tornado, base 750 m down so the debris sits on the updraft peak.⟧ */
    if (disaster_add_tornado(world, (struct Vec3){ 0.0, -750.0, 0.0 }, 80.0, 60.0, 1500.0,
                             (struct Vec3){ 4.0, 0.0, 0.0 }, 1.0, 0.35,
                             &tornado_id) != ERR_OK)
        goto fail;

    /* ⟦5. 帧：推进、施加、步进、统计接触。|5. The frame: advance, apply, step, count the contacts.⟧ */
    if (!world_init_collision_event_ring(world, 4096)._0) goto fail;

    for (int f = 0; f < 900; f++) {
        if (disaster_advance(world, DT) != ERR_OK) goto fail;
        if (disaster_apply_forces(world, 1.225, 1.0, 0.36, DT, Bool_TRUE,
                                  &bodies, &hail) != ERR_OK)
            goto fail;
        world_step(world, DT);

        uint32_t n = world_drain_collision_event_ring(world, events, 1024);
        for (uint32_t i = 0; i < n; i++)
            if (events[i].started._0 != 0 && events[i].removed._0 == 0)
                impacts++;

        if (f % 60 == 0) {
            rigid_body_get_translation_out(world, debris[0], &pose);
            rigid_body_get_linvel_out(world, debris[0], &vel);
            disaster_sample_wind(world, (struct Vec3){ 60.0, 0.0, 0.0 }, &wind);
            printf("t=%5.1f s bodies=%4u hail=%u impacts=%5ld "
                   "box0 y=%7.2f vy=%6.2f wind=%5.1f m/s grains=%u\n",
                   f * DT, bodies, hail, impacts, pose.y, vel.y,
                   hypot(wind.x - 4.0, wind.z), granular_particle_count(world, bed));
        }
    }

    /* ⟦6. 拆除：按 ID 移除源，然后销毁世界。|6. Tear down: the source by its id, then the world.⟧ */
    if (disaster_remove(world, tornado_id) != ERR_OK) goto fail;
    printf("total debris impacts: %ld\n", impacts);

    world_destroy(world);
    return 0;

fail:
    fprintf(stderr, "tornado: %s\n", last_error_message());
    if (world != NULL) world_destroy(world);
    return 1;
}"##;

const TD_ALL_FFM: &str = r##"// ⟦TornadoFfm.java -- 通过 java.lang.foreign 实现的同一涡旋场景：四十个|TornadoFfm.java -- the same vortex scene through java.lang.foreign: forty⟧
// ⟦箱子、800 颗粒床、一个源、900 帧。|boxes, an 800-grain bed, one source, 900 frames.⟧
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

public final class TornadoFfm {
    private static final Linker LINKER = Linker.nativeLinker();

    private static final MemoryLayout VEC3 = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
    private static final MemoryLayout QUAT = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE);
    private static final MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);
    // ⟦struct Obb { Vec3 center; Vec3 half_extents; Quat rotation; }|struct Obb { Vec3 center; Vec3 half_extents; Quat rotation; }⟧
    private static final MemoryLayout OBB  = MemoryLayout.structLayout(VEC3, VEC3, QUAT);
    // ⟦struct CollisionEventRecord：Bool started、handle、handle、Bool sensor、Bool removed。|struct CollisionEventRecord: Bool started, handle, handle, Bool sensor, Bool removed.⟧
    private static final MemoryLayout EVENT = MemoryLayout.structLayout(
            JAVA_BYTE, MemoryLayout.paddingLayout(7),
            JAVA_LONG, JAVA_LONG,
            JAVA_BYTE, JAVA_BYTE,
            MemoryLayout.paddingLayout(6));

    private static MethodHandle down(SymbolLookup lib, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(
                () -> new IllegalStateException("missing export: " + name)), fd);
    }

    private static MemorySegment vec(Arena arena, double x, double y, double z) {
        MemorySegment v = arena.allocate(VEC3);
        v.set(C_DOUBLE, 0, x);
        v.set(C_DOUBLE, 8, y);
        v.set(C_DOUBLE, 16, z);
        return v;
    }

    private static MemorySegment obb(Arena arena,
                                     double cx, double cy, double cz,
                                     double hx, double hy, double hz) {
        MemorySegment o = arena.allocate(OBB);
        o.set(C_DOUBLE, 0, cx);
        o.set(C_DOUBLE, 8, cy);
        o.set(C_DOUBLE, 16, cz);
        o.set(C_DOUBLE, 24, hx);
        o.set(C_DOUBLE, 32, hy);
        o.set(C_DOUBLE, 40, hz);
        o.set(C_DOUBLE, 48, 0.0);   // ⟦Quat.i|Quat.i⟧
        o.set(C_DOUBLE, 56, 0.0);   // ⟦Quat.j|Quat.j⟧
        o.set(C_DOUBLE, 64, 0.0);   // ⟦Quat.k|Quat.k⟧
        o.set(C_DOUBLE, 72, 1.0);   // ⟦Quat.w|Quat.w⟧
        return o;
    }

    public static void main(String[] args) throws Throwable {
        try (Arena arena = Arena.ofConfined()) {
            SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(args[0]), arena);  // ⟦mps_ffm|mps_ffm⟧
            MethodHandle supports = down(probe, "abi_supports_ffm", FunctionDescriptor.of(BOOL));
            if (((MemorySegment) supports.invokeExact((SegmentAllocator) arena)).get(JAVA_BYTE, 0) == 0)
                throw new IllegalStateException("cdylib reports no FFM surface");

            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(args[1]), arena);    // ⟦libmps|libmps⟧
            MethodHandle worldCreate  = down(lib, "world_create", FunctionDescriptor.of(ADDRESS, VEC3));
            MethodHandle worldStep    = down(lib, "world_step", FunctionDescriptor.ofVoid(ADDRESS, C_DOUBLE));
            MethodHandle worldDestroy = down(lib, "world_destroy", FunctionDescriptor.ofVoid(ADDRESS));

            MethodHandle bodyCreate  = down(lib, "rigid_body_builder_create",
                    FunctionDescriptor.of(ADDRESS, JAVA_INT));
            MethodHandle bodyMove    = down(lib, "rigid_body_builder_set_translation",
                    FunctionDescriptor.ofVoid(ADDRESS, VEC3));
            MethodHandle bodyBuild   = down(lib, "rigid_body_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle bodyInsert  = down(lib, "world_insert_rigid_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle obbCreate   = down(lib, "collider_builder_create_obb",
                    FunctionDescriptor.of(ADDRESS, OBB));
            MethodHandle setEvents   = down(lib, "collider_builder_set_active_events",
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_INT));
            MethodHandle colliderBuild = down(lib, "collider_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle colliderInsert = down(lib, "world_insert_collider_with_parent",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS, JAVA_LONG));
            MethodHandle readPose = down(lib, "rigid_body_get_translation_out",
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_LONG, ADDRESS));
            MethodHandle readVel = down(lib, "rigid_body_get_linvel_out",
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_LONG, ADDRESS));

            MethodHandle granularCreate = down(lib, "granular_create",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, VEC3,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE));
            MethodHandle granularAdd = down(lib, "granular_add_particle",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE,
                            C_DOUBLE, C_DOUBLE));
            MethodHandle granularEnable = down(lib, "granular_enable_collision",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, C_DOUBLE, BOOL));
            MethodHandle grainCount = down(lib, "granular_particle_count",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT));

            MethodHandle tornado = down(lib, "disaster_add_tornado",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, VEC3, C_DOUBLE, C_DOUBLE,
                            C_DOUBLE, VEC3, C_DOUBLE, C_DOUBLE, ADDRESS));
            MethodHandle advance = down(lib, "disaster_advance",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, C_DOUBLE));
            MethodHandle apply = down(lib, "disaster_apply_forces",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE,
                            BOOL, ADDRESS, ADDRESS));
            MethodHandle sampleWind = down(lib, "disaster_sample_wind",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, VEC3, ADDRESS));
            MethodHandle remove = down(lib, "disaster_remove",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT));

            // ⟦事件环只创建一次，然后以原始 32 字节记录排空：|The event ring is created once, then drained as raw 32-byte records:⟧
            // ⟦没有结构体返回，只有一个字节缓冲区和两个偏移量。|no struct return, just a byte buffer and two offsets.⟧
            MethodHandle initRing = down(lib, "world_init_collision_event_ring",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT));
            MethodHandle drainRing = down(lib, "world_drain_collision_event_ring",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, ADDRESS, JAVA_INT));

            MemorySegment world = (MemorySegment) worldCreate.invokeExact(vec(arena, 0.0, -9.81, 0.0));
            if (world.address() == 0L) throw new IllegalStateException("world_create refused");
            try {
                // ⟦1. 地面：300 x 300 m，顶面位于 y = 0。|1. Ground: 300 x 300 m, top face at y = 0.⟧
                long ground = (long) bodyInsert.invokeExact(world,
                        (MemorySegment) bodyBuild.invokeExact(
                                (MemorySegment) bodyCreate.invokeExact(1)));   // ⟦BodyStatus_Fixed|BodyStatus_Fixed⟧
                colliderInsert.invokeExact(world,
                        (MemorySegment) colliderBuild.invokeExact(
                                (MemorySegment) obbCreate.invokeExact(
                                        obb(arena, 0, -0.5, 0, 150, 0.5, 150))),
                        ground);

                // ⟦2. 五个环上的四十个箱子，每个碰撞体都带有 COLLISION_EVENTS。|2. Forty boxes on five rings, each collider carrying COLLISION_EVENTS.⟧
                double[] ring = { 15.0, 30.0, 60.0, 90.0, 150.0 };
                long[] debris = new long[40];
                for (int i = 0; i < 40; i++) {
                    double r = ring[i / 8];
                    double a = (i % 8) * Math.PI / 4.0;
                    MemorySegment builder = (MemorySegment) bodyCreate.invokeExact(0);
                    bodyMove.invokeExact(builder, vec(arena, r * Math.cos(a), 0.3, r * Math.sin(a)));
                    long body = (long) bodyInsert.invokeExact(world,
                            (MemorySegment) bodyBuild.invokeExact(builder));
                    MemorySegment collider = (MemorySegment) obbCreate.invokeExact(
                            obb(arena, 0, 0, 0, 0.3, 0.3, 0.3));
                    setEvents.invokeExact(collider, 1);              // ⟦ActiveEvents::COLLISION_EVENTS|ActiveEvents::COLLISION_EVENTS⟧
                    colliderInsert.invokeExact(world,
                            (MemorySegment) colliderBuild.invokeExact(collider), body);
                    debris[i] = body;
                }

                // ⟦3. 颗粒床，然后是它的代理耦合。|3. The granular bed, then its proxy coupling.⟧
                int bed = (int) granularCreate.invokeExact(world, vec(arena, 0, -9.81, 0),
                        0.05, 900.0, 0.6, 0.65, 0.35);
                if (bed < 0) throw new IllegalStateException("granularCreate");
                for (int ix = 0; ix < 20; ix++)
                    for (int iz = 0; iz < 20; iz++)
                        for (int iy = 0; iy < 2; iy++)
                            if ((int) granularAdd.invokeExact(world, bed,
                                    40.0 - 1.045 + ix * 0.11, 0.05 + iy * 0.11, -1.045 + iz * 0.11,
                                    0.0, 0.0, 0.0,               // ⟦静止|at rest⟧
                                    0.002,                       // ⟦质量（kg）|mass (kg)⟧
                                    0.05) < 0)                   // ⟦半径（m）|radius (m)⟧
                                throw new IllegalStateException("grain");

                MemorySegment on = arena.allocate(BOOL);
                on.set(JAVA_BYTE, 0, (byte) 1);
                if (((MemorySegment) granularEnable.invokeExact(arena, world, bed, 0.05, on))
                        .get(JAVA_BYTE, 0) == 0)
                    throw new IllegalStateException("coupling");

                // ⟦4. 龙卷风，底部下移 750 m，使碎片位于上升气流峰值处。|4. The tornado, base 750 m down so the debris sits on the updraft peak.⟧
                MemorySegment outId = arena.allocate(4);
                if ((byte) tornado.invokeExact(world, vec(arena, 0, -750, 0), 80.0, 60.0, 1_500.0,
                        vec(arena, 4.0, 0, 0), 1.0, 0.35, outId) != 0)
                    throw new IllegalStateException("tornado");
                int tornadoId = outId.get(JAVA_INT, 0);

                // ⟦5. 帧：推进、施加、步进、统计接触。|5. The frame: advance, apply, step, count the contacts.⟧
                if (((MemorySegment) initRing.invokeExact(arena, world, 4_096)).get(JAVA_BYTE, 0) == 0)
                    throw new IllegalStateException("ring");
                MemorySegment events = arena.allocate(EVENT.byteSize() * 1_024, 8);
                MemorySegment bodies = arena.allocate(4);
                MemorySegment hail   = arena.allocate(4);
                MemorySegment wind   = arena.allocate(VEC3);
                MemorySegment pose   = arena.allocate(VEC3);
                MemorySegment vel    = arena.allocate(VEC3);
                MemorySegment wake   = arena.allocate(BOOL);
                wake.set(JAVA_BYTE, 0, (byte) 1);
                double dt = 1.0 / 60.0;
                long impacts = 0;

                for (int f = 0; f < 900; f++) {
                    if ((byte) advance.invokeExact(world, dt) != 0)
                        throw new IllegalStateException("advance");
                    if ((byte) apply.invokeExact(world, 1.225, 1.0, 0.36, dt, wake,
                            bodies, hail) != 0)
                        throw new IllegalStateException("apply");
                    worldStep.invokeExact(world, dt);

                    int n = (int) drainRing.invokeExact(world, events, 1_024);
                    for (int i = 0; i < n; i++)
                        if (events.get(JAVA_BYTE, i * 32L) != 0              // ⟦已开始|started⟧
                                && events.get(JAVA_BYTE, i * 32L + 24) == 0) // ⟦不是传感器|not a sensor⟧
                            impacts++;

                    if (f % 60 == 0) {
                        readPose.invokeExact(world, debris[0], pose);
                        readVel.invokeExact(world, debris[0], vel);
                        if ((byte) sampleWind.invokeExact(world, vec(arena, 60, 0, 0), wind) != 0)
                            throw new IllegalStateException("wind");
                        System.out.printf("t=%5.1f s bodies=%4d hail=%d impacts=%5d "
                                        + "box0 y=%7.2f vy=%6.2f wind=%5.1f m/s grains=%d%n",
                                f * dt,
                                bodies.get(JAVA_INT, 0),
                                hail.get(JAVA_INT, 0),
                                impacts,
                                pose.get(C_DOUBLE, 8),
                                vel.get(C_DOUBLE, 8),
                                Math.hypot(wind.get(C_DOUBLE, 0) - 4.0, wind.get(C_DOUBLE, 16)),
                                (int) grainCount.invokeExact(world, bed));
                    }
                }

                // ⟦6. 拆除：按 ID 移除源，然后销毁世界。|6. Tear down: the source by its id, then the world.⟧
                if ((byte) remove.invokeExact(world, tornadoId) != 0)
                    throw new IllegalStateException("remove");
                System.out.printf("total debris impacts: %d%n", impacts);
            } finally {
                worldDestroy.invokeExact(world);
            }
        }
    }
}"##;

const TD_ALL_RUST: &str = r##"// ⟦tornado.rs -- 公共 C ABI 上的同一涡旋场景：`#[repr(C)]`|tornado.rs -- the same vortex scene on the public C ABI: `#[repr(C)]`⟧
// ⟦头文件值类型的镜像和 `unsafe extern "C"` 导出。|mirrors of the header's value types and `unsafe extern "C"` exports.⟧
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

/// ⟦struct Bool { uint8_t _0; } -- 一个字节，按值传入和返回。|struct Bool { uint8_t _0; } -- one byte, passed and returned by value.⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct Bool { _0: u8 }

/// ⟦struct CollisionEventRecord { Bool started; u64 collider1, collider2;|struct CollisionEventRecord { Bool started; u64 collider1, collider2;⟧
///                                ⟦Bool sensor; Bool removed; }|Bool sensor; Bool removed; }⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct CollisionEventRecord {
    started: Bool,
    collider1: u64,
    collider2: u64,
    sensor: Bool,
    removed: Bool,
}

const BOOL_TRUE: Bool = Bool { _0: 1 };

unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut c_void;
    fn world_destroy(world: *mut c_void);
    fn world_step(world: *mut c_void, delta_seconds: f64);

    fn rigid_body_builder_create(status: u32) -> *mut c_void;
    fn rigid_body_builder_set_translation(builder: *mut c_void, translation: Vec3);
    fn rigid_body_builder_build(builder: *mut c_void) -> *mut c_void;
    fn world_insert_rigid_body(world: *mut c_void, body: *mut c_void) -> u64;
    fn collider_builder_create_obb(obb: Obb) -> *mut c_void;
    fn collider_builder_set_active_events(builder: *mut c_void, active_events_bits: u32);
    fn collider_builder_build(builder: *mut c_void) -> *mut c_void;
    fn world_insert_collider_with_parent(
        world: *mut c_void,
        collider: *mut c_void,
        parent: u64,
    ) -> u64;

    fn granular_create(
        world: *mut c_void,
        gravity: Vec3,
        particle_radius: f64,
        normal_stiffness: f64,
        normal_damping: f64,
        friction: f64,
        tangential_damping: f64,
    ) -> u32;
    fn granular_add_particle(
        world: *mut c_void,
        id: u32,
        x: f64,
        y: f64,
        z: f64,
        vx: f64,
        vy: f64,
        vz: f64,
        mass: f64,
        radius: f64,
    ) -> u32;
    fn granular_enable_collision(
        world: *mut c_void,
        id: u32,
        particle_radius: f64,
        enabled: Bool,
    ) -> Bool;
    fn granular_particle_count(world: *const c_void, id: u32) -> u32;

    fn disaster_add_tornado(
        world: *mut c_void,
        base: Vec3,
        max_wind: f64,
        core_radius: f64,
        top_height: f64,
        translation: Vec3,
        spin: f64,
        updraft_fraction: f64,
        out_id: *mut u32,
    ) -> u8;
    fn disaster_sample_wind(world: *mut c_void, point: Vec3, out_wind: *mut Vec3) -> u8;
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

    fn world_init_collision_event_ring(world: *mut c_void, capacity: u32) -> Bool;
    fn world_drain_collision_event_ring(
        world: *const c_void,
        out_events: *mut CollisionEventRecord,
        capacity: u32,
    ) -> u32;

    fn rigid_body_get_translation_out(world: *const c_void, body: u64, out: *mut Vec3);
    fn rigid_body_get_linvel_out(world: *const c_void, body: u64, out: *mut Vec3);
    fn last_error_code() -> u32;
    fn last_error_message() -> *const c_char;
}

/// ⟦C ABI 通过线程局部错误槽报告失败，从不 panic。|The C ABI reports failure through the thread-local error slot, never a panic.⟧
fn fail(context: &str) -> ! {
    let code = unsafe { last_error_code() };
    let message = unsafe { CStr::from_ptr(last_error_message()) };
    panic!("{context}: {} (code {code})", message.to_string_lossy());
}

fn main() {
    unsafe {
        let world = world_create(Vec3 { x: 0.0, y: -9.81, z: 0.0 });
        if world.is_null() {
            fail("world_create");
        }

        // ⟦1. 地面：300 x 300 m，顶面位于 y = 0。|1. Ground: 300 x 300 m, top face at y = 0.⟧
        let ground = world_insert_rigid_body(
            world,
            rigid_body_builder_build(rigid_body_builder_create(1)), // ⟦BodyStatus_Fixed|BodyStatus_Fixed⟧
        );
        let slab = Obb {
            center: Vec3 { x: 0.0, y: -0.5, z: 0.0 },
            half_extents: Vec3 { x: 150.0, y: 0.5, z: 150.0 },
            rotation: Quat { i: 0.0, j: 0.0, k: 0.0, w: 1.0 },
        };
        world_insert_collider_with_parent(
            world,
            collider_builder_build(collider_builder_create_obb(slab)),
            ground,
        );

        // ⟦2. 五个环上的四十个箱子，每个碰撞体都带有 COLLISION_EVENTS。|2. Forty boxes on five rings, each collider carrying COLLISION_EVENTS.⟧
        let ring = [15.0, 30.0, 60.0, 90.0, 150.0];
        let mut debris = [0u64; 40];
        for i in 0..40 {
            let r = ring[i / 8];
            let a = (i % 8) as f64 * std::f64::consts::PI / 4.0;
            let builder = rigid_body_builder_create(0); // ⟦BodyStatus_Dynamic|BodyStatus_Dynamic⟧
            rigid_body_builder_set_translation(
                builder,
                Vec3 { x: r * a.cos(), y: 0.3, z: r * a.sin() },
            );
            debris[i] = world_insert_rigid_body(world, rigid_body_builder_build(builder));

            let collider = collider_builder_create_obb(Obb {
                center: Vec3 { x: 0.0, y: 0.0, z: 0.0 },
                half_extents: Vec3 { x: 0.3, y: 0.3, z: 0.3 },
                rotation: Quat { i: 0.0, j: 0.0, k: 0.0, w: 1.0 },
            });
            collider_builder_set_active_events(collider, 1);
            world_insert_collider_with_parent(world, collider_builder_build(collider), debris[i]);
        }

        // ⟦3. 颗粒床，然后是它的代理耦合。|3. The granular bed, then its proxy coupling.⟧
        let bed = granular_create(
            world,
            Vec3 { x: 0.0, y: -9.81, z: 0.0 },
            0.05,
            900.0,
            0.6,
            0.65,
            0.35,
        );
        if bed == u32::MAX {
            fail("granular_create");
        }
        for ix in 0..20 {
            for iz in 0..20 {
                for iy in 0..2 {
                    let index = granular_add_particle(
                        world,
                        bed,
                        40.0 - 1.045 + ix as f64 * 0.11,
                        0.05 + iy as f64 * 0.11,
                        -1.045 + iz as f64 * 0.11,
                        0.0,
                        0.0,
                        0.0,
                        0.002,
                        0.05,
                    );
                    if index == u32::MAX {
                        fail("grain");
                    }
                }
            }
        }
        if granular_enable_collision(world, bed, 0.05, BOOL_TRUE)._0 == 0 {
            fail("coupling");
        }

        // ⟦4. 龙卷风，底部下移 750 m，使碎片位于上升气流峰值处。|4. The tornado, base 750 m down so the debris sits on the updraft peak.⟧
        let mut tornado_id = 0u32;
        if disaster_add_tornado(
            world,
            Vec3 { x: 0.0, y: -750.0, z: 0.0 },
            80.0,
            60.0,
            1_500.0,
            Vec3 { x: 4.0, y: 0.0, z: 0.0 },
            1.0,
            0.35,
            &mut tornado_id,
        ) != 0
        {
            fail("tornado");
        }

        // ⟦5. 帧：推进、施加、步进、统计接触。|5. The frame: advance, apply, step, count the contacts.⟧
        if world_init_collision_event_ring(world, 4_096)._0 == 0 {
            fail("ring");
        }
        let mut events = [CollisionEventRecord {
            started: Bool { _0: 0 },
            collider1: 0,
            collider2: 0,
            sensor: Bool { _0: 0 },
            removed: Bool { _0: 0 },
        }; 1_024];
        let mut bodies = 0u32;
        let mut hail = 0u32;
        let mut impacts = 0u64;

        for f in 0..900 {
            if disaster_advance(world, DT) != 0 {
                fail("advance");
            }
            if disaster_apply_forces(
                world,
                1.225,
                1.0,
                0.36,
                DT,
                BOOL_TRUE,
                &mut bodies,
                &mut hail,
            ) != 0
            {
                fail("apply");
            }
            world_step(world, DT);

            let n = world_drain_collision_event_ring(world, events.as_mut_ptr(), 1_024);
            for event in &events[..n as usize] {
                if event.started._0 != 0 && event.removed._0 == 0 {
                    impacts += 1;
                }
            }

            if f % 60 == 0 {
                let mut pose = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
                let mut vel = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
                let mut wind = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
                rigid_body_get_translation_out(world, debris[0], &mut pose);
                rigid_body_get_linvel_out(world, debris[0], &mut vel);
                disaster_sample_wind(world, Vec3 { x: 60.0, y: 0.0, z: 0.0 }, &mut wind);
                println!(
                    "t={:5.1} s bodies={bodies:4} hail={hail} impacts={impacts:5} \
                     box0 y={:7.2} vy={:6.2} wind={:5.1} m/s grains={}",
                    f as f64 * DT,
                    pose.y,
                    vel.y,
                    (wind.x - 4.0).hypot(wind.z),
                    granular_particle_count(world, bed)
                );
            }
        }

        // ⟦6. 拆除：按 ID 移除源，然后销毁世界。|6. Tear down: the source by its id, then the world.⟧
        if disaster_remove(world, tornado_id) != 0 {
            fail("remove");
        }
        println!("total debris impacts: {impacts}");

        world_destroy(world);
    }
}"##;

/// Tornado tutorial — a debris field and a granular bed under one Rankine
/// vortex, with the measured profile and the contacts it throws.
///
/// Prose lives in `i18n/locales/*.ftl` (`td-*`); the code lives in the constants
/// above so a snippet can never be mangled by the i18n pipeline.
pub fn TornadoTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-tornado", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("td-tag") } }
                h1 { class: "page-title", { t!("td-title") } }
                p { class: "page-desc", { t!("td-desc") } }
            }
            div { class: "page-index", "T·38" }
        }

        // ── Opening ─────────────────────────────────────────────────────
        div { class: "section-card",
            p { class: "p-lead", { t!("td-intro") } }
        }

        // ── 1. The debris field and the source ──────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("td-s1-title") } }
            p { class: "p-lead", { t!("td-s1-p1") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(TD_SCENE) } } }
            }
            p { class: "p-muted", { t!("td-s1-p2") } }
            p { class: "p-muted", { t!("td-s1-p3") } }
        }

        // ── 2. The parameters ───────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("td-s2-title") } }
            p { class: "p-lead", { t!("td-s2-p1") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("td-s2-t-h1") } }
                        th { { t!("td-s2-t-h2") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("td-s2-t-r1c1") } }
                            td { { t!("td-s2-t-r1c2") } }
                        }
                        tr {
                            td { { t!("td-s2-t-r2c1") } }
                            td { { t!("td-s2-t-r2c2") } }
                        }
                        tr {
                            td { { t!("td-s2-t-r3c1") } }
                            td { { t!("td-s2-t-r3c2") } }
                        }
                        tr {
                            td { { t!("td-s2-t-r4c1") } }
                            td { { t!("td-s2-t-r4c2") } }
                        }
                        tr {
                            td { { t!("td-s2-t-r5c1") } }
                            td { { t!("td-s2-t-r5c2") } }
                        }
                        tr {
                            td { { t!("td-s2-t-r6c1") } }
                            td { { t!("td-s2-t-r6c2") } }
                        }
                        tr {
                            td { { t!("td-s2-t-r7c1") } }
                            td { { t!("td-s2-t-r7c2") } }
                        }
                    }
                }
            }
            p { class: "p-muted", { t!("td-s2-p2") } }
        }

        // ── 3. Measured against Rankine ─────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("td-s3-title") } }
            p { class: "p-lead", { t!("td-s3-p1") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(TD_RANKINE) } } }
            }
            p { class: "p-muted", { t!("td-s3-p2") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(TD_OUT) } } }
            }
            p { class: "p-muted", { t!("td-s3-p3") } }
        }

        // ── 4. The frame order and the impact counter ───────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("td-s4-title") } }
            p { class: "p-lead", { t!("td-s4-p1") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(TD_FRAME) } } }
            }
            p { class: "p-muted", { t!("td-s4-p2") } }
            div { class: "callout-note",
                p { { t!("td-s4-p3") } }
            }
            p { class: "p-muted", { t!("td-s4-p4") } }
        }

        // ── 5. The granular bed in the vortex ───────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("td-s5-title") } }
            p { class: "p-lead", { t!("td-s5-p1") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(TD_GRAIN) } } }
            }
            p { class: "p-muted", { t!("td-s5-p2") } }
            p { class: "p-muted", { t!("td-s5-p3") } }
            p { class: "p-muted", { t!("td-s5-p4") } }
        }

        // ── 6. The complete vortex scene ────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("td-s6-title") } }
            p { class: "p-lead", { t!("td-s6-p1") } }
            // Four frames: the C ABI is the reference, the JNI and FFM hosts
            // reach the same exports, and the Rust host links them directly.
            div { class: "code-lang-group",
                pre { "data-lang": "c", code { { crate::code_loc::loc(TD_ALL_C) } } }
                pre { "data-lang": "jni", code { { crate::code_loc::loc(TD_ALL) } } }
                pre { "data-lang": "ffm", code { { crate::code_loc::loc(TD_ALL_FFM) } } }
                pre { "data-lang": "rust", code { { crate::code_loc::loc(TD_ALL_RUST) } } }
            }
            p { class: "p-muted", { t!("td-s6-p2") } }
        }

        }
    }
}
