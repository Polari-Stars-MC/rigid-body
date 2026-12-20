use dioxus::prelude::*;
use dioxus_i18n::t;

// The snippets stay in module-level constants: a literal inside `rsx!` is parsed
// as a format string, so a brace in Java would start an interpolation. Every
// symbol below is a published entry of the C header and of the JNI surface, and
// every number quoted in the prose was checked against the header or the model
// it comes from.

const CT_BLOCK: &str = r##"// ⟦地面、颗粒堆和六个断裂网格：风暴袭击的街区|Ground, pile and six fracture meshes: the block the storms hit⟧
long world = worldCreate(0, -9.81, 0);

// ⟦地面：一块固定平板，让街区与碎片有落脚之处|The ground: one fixed slab so the block and the debris have something to land on⟧
long ground = worldInsertRigidBody(world, rigidBodyBuilderBuild(rigidBodyBuilderCreate(1))); // ⟦BodyStatus_Fixed|BodyStatus_Fixed⟧
worldInsertColliderWithParent(world,
        colliderBuilderBuild(colliderBuilderCreateObb(0, -0.5, 0, 200, 0.5, 200, 0, 0, 0, 1)),
        ground);

// ⟦颗粒堆：一个 DEM 体，一个颗粒半径加四个接触参数|The pile: one DEM body, a grain radius plus the four contact parameters⟧
long pileId = softGranularCreate(world, 0, -9.81, 0,
        0.6,     // ⟦particle_radius (m)：在此校验，不存储|particle_radius (m): validated here and not stored⟧
        2.0e5,   // ⟦normal_stiffness (N/m)|normal_stiffness (N/m)⟧
        40.0,    // ⟦normal_damping (N s/m)|normal_damping (N s/m)⟧
        0.6,     // ⟦friction|friction⟧
        0.2);    // ⟦tangential_damping, 0..1|tangential_damping, 0..1⟧
if (pileId < 0) throw new IllegalStateException("pile: " + abiLastErrorCode());
int pile = (int) pileId;

// ⟦所有建筑共用一种材料：FractureMaterial 包含五个 f64 槽位|One material for every building: FractureMaterial is five f64 slots⟧
MemorySegment material = arena.allocate(40);
material.set(ValueLayout.JAVA_DOUBLE, 0, 30e9);      // ⟦youngs_modulus (Pa)|youngs_modulus (Pa)⟧
material.set(ValueLayout.JAVA_DOUBLE, 8, 0.2);       // ⟦poisson_ratio|poisson_ratio⟧
material.set(ValueLayout.JAVA_DOUBLE, 16, 1.0e6);    // ⟦fracture_toughness|fracture_toughness⟧
material.set(ValueLayout.JAVA_DOUBLE, 24, 100.0);    // ⟦surface_energy|surface_energy⟧
material.set(ValueLayout.JAVA_DOUBLE, 32, 400.0);    // ⟦density (kg/m3)|density (kg/m3)⟧

int[] buildings = new int[6];
MemorySegment seeds = arena.allocate(24L * 24);      // ⟦24 个 Vec3 种子，每栋建筑复用|24 Vec3 seeds, reused per building⟧
for (int b = 0; b < 6; b++) {
    double bx = -12.0 + (b % 3) * 12.0;              // ⟦三列|three columns⟧
    double bz = -6.0 + (b / 3) * 12.0;               // ⟦两行|two rows⟧

    // ⟦24 个种子，位于 4 x 8 x 4 m 块体局部盒内的 2 x 4 x 3 晶格上|24 seeds on a 2 x 4 x 3 lattice inside the local box of a 4 x 8 x 4 m block⟧
    int s = 0;
    for (int ix = 0; ix < 2; ix++)
        for (int iy = 0; iy < 4; iy++)
            for (int iz = 0; iz < 3; iz++) {
                seeds.set(ValueLayout.JAVA_DOUBLE, s * 24L,      -1.0 + ix * 2.0);
                seeds.set(ValueLayout.JAVA_DOUBLE, s * 24L + 8,  -2.4 + iy * 1.6);
                seeds.set(ValueLayout.JAVA_DOUBLE, s * 24L + 16, -1.2 + iz * 1.2);
                s++;
            }

    long raw = fractureMeshBodyCreateWithVoronoi(world,
            1 /* ⟦ShapeType_Cuboid|ShapeType_Cuboid⟧ */, 2.0, 4.0, 2.0, 0,   // ⟦半边长；d 未使用|half extents; d is unused⟧
            bx, 4.0, bz,                                  // ⟦中心：底面位于 y = 0|centre: the base sits at y = 0⟧
            -2.0, -4.0, -2.0, 2.0, 4.0, 2.0,              // ⟦局部空间中的断裂盒|fracture box in local space⟧
            seeds.address(), 24, material.address(),
            0 /* ⟦connect_fragments|connect_fragments⟧ */, 0.05 /* ⟦edge_shrink|edge_shrink⟧ */);
    if (raw == 0xFFFF_FFFFL)                          // ⟦u32::MAX：创建被拒绝|u32::MAX: the create was rejected⟧
        throw new IllegalStateException("building: " + abiLastErrorCode());
    buildings[b] = (int) raw;                         // ⟦稳定的网格 id，不是刚体句柄|the stable mesh id, not a body handle⟧

    // ⟦低断裂阈值：模式 1（应力强度），单位与传入 setStress 的相同|Low break threshold: mode 1 (stress intensity), in the units fed to setStress⟧
    if (!fractureMeshBodySetTrigger(world, buildings[b], 1, 2_000.0))
        throw new IllegalStateException("trigger: " + abiLastErrorCode());

    // ⟦最大半边长小于 2 m 的每一块都变成颗粒堆中的一颗颗粒|Every piece below 2 m of largest half-extent becomes one grain in the pile⟧
    if (!fractureMeshBodyLinkGranularDebris(world, buildings[b], pile,
            2.0,     // ⟦size_threshold：碎块的最大半边长|size_threshold: largest half-extent of the piece⟧
            2_000.0, // ⟦grain_mass (kg)，由调用方选定，不由碎块推导|grain_mass (kg), caller-chosen, not derived from the piece⟧
            0.6))    // ⟦grain_radius (m)，颗粒堆寻址所用的半径|grain_radius (m), the radius the pile is addressed with⟧
        throw new IllegalStateException("debris link: " + abiLastErrorCode());
}"##;

const CT_SOURCES: &str = r##"// ⟦三个源、三个 id：每次注册写入一个每世界 u32 槽位|Three sources, three ids: each registration writes one per-world u32 slot⟧
MemorySegment outId = arena.allocate(4);

// ⟦1) 台风位于东侧 30 km：最大风速半径 30 km 处 45 m/s，向西偏南漂移|1) Typhoon 30 km east: 45 m/s at a 30 km radius of maximum wind, drifting west-southwest⟧
if (disasterAddTyphoon(world,
        30_000, 0, 0,          // ⟦中心：位于街区东侧 30 km|centre: 30 km east of the block⟧
        45.0, 30_000.0,        // ⟦max_wind (m/s), radius_max_wind (m)|max_wind (m/s), radius_max_wind (m)⟧
        -8.0, 0, -3.0,         // ⟦translation (m/s)|translation (m/s)⟧
        1.0,                   // ⟦spin：+1 为逆时针|spin: +1 counter-clockwise⟧
        0, 0, 0,               // ⟦流入 / 高度指数 / 参考高度：默认值|inflow / height exponent / reference height: defaults⟧
        outId.address()) != 0)
    throw new IllegalStateException("typhoon: " + abiLastErrorCode());
int typhoon = outId.get(ValueLayout.JAVA_INT, 0);

// ⟦2) 龙卷风横穿街区：12 m 核心边缘处 80 m/s，以 4 m/s 向东移动|2) Tornado crossing the block: 80 m/s on a 12 m core edge, moving 4 m/s east⟧
if (disasterAddTornado(world,
        0, 0, 0,               // ⟦base：街区中心，轴垂直|base: the block centre, axis vertical⟧
        80.0, 12.0,            // ⟦max_wind (m/s), core_radius (m)|max_wind (m/s), core_radius (m)⟧
        600.0,                 // ⟦top_height (m)：1.2 km 处风力消失|top_height (m): the wind is gone at 1.2 km⟧
        4.0, 0, 0,             // ⟦translation (m/s)：漏斗向东漂移|translation (m/s): the funnel drifts east⟧
        1.0, 0.35,             // ⟦spin：+1，updraft：max_wind 的 35 %|spin: +1, updraft: 35 % of max_wind⟧
        outId.address()) != 0)
    throw new IllegalStateException("tornado: " + abiLastErrorCode());
int tornado = outId.get(ValueLayout.JAVA_INT, 0);

// ⟦3) 街区上空的冰雹：40 m 圆盘，参考面积每 m2 期望 400 次撞击|3) Hail over the block: a 40 m disc, 400 expected impacts per m2 of reference area⟧
if (disasterAddHail(world,
        0, 0, 0,               // ⟦圆盘中心：街区|disc centre: the block⟧
        40.0,                  // ⟦radius (m)，水平覆盖范围|radius (m), a horizontal footprint⟧
        400.0,                 // ⟦intensity：参考面积每 m2 每秒期望撞击次数|intensity: expected impacts per m2 of reference area per second⟧
        0.01,                  // ⟦hail radius (m)|hail radius (m)⟧
        outId.address()) != 0)
    throw new IllegalStateException("hail: " + abiLastErrorCode());
int hail = outId.get(ValueLayout.JAVA_INT, 0);"##;

const CT_FRAME: &str = r##"MemorySegment outBodies  = arena.allocate(4);    // ⟦u32：本次调用受到风力的刚体数|u32: bodies that took wind force this call⟧
MemorySegment outImpacts = arena.allocate(4);    // ⟦u32：本次调用施加的冰雹冲量数|u32: hail impulses delivered this call⟧
MemorySegment wind       = arena.allocate(24);   // ⟦Vec3：采样的阵风|Vec3: the sampled gust⟧
double dt = 1.0 / 60.0;
int collapsed = 0;

for (int f = 0; f < 600; f++) {
    // ⟦1. 推进：每个风暴中心按 translation * dt 移动，冰雹时钟前进|1. advance: every storm centre moves by translation * dt, the hail clock ticks⟧
    if (disasterAdvance(world, dt) != 0)
        throw new IllegalStateException("advance: " + abiLastErrorCode());

    // ⟦2. 宿主的断裂规则：在每个屋顶采样阵风并作为应力上报|2. the host's break rule: sample the gust at each roof and report it as stress⟧
    for (int b = 0; b < 6; b++) {
        boolean broken = fractureMeshBodyIsFractured(world, buildings[b]);
        if (abiLastErrorCode() != 0)                 // ⟦过期的 id 也会得到 false|false also answers for a stale id⟧
            throw new IllegalStateException("mesh " + buildings[b]);
        if (broken) continue;

        if (disasterSampleWind(world, -12.0 + (b % 3) * 12.0, 8.0, -6.0 + (b / 3) * 12.0,
                wind.address()) != 0)
            throw new IllegalStateException("wind: " + abiLastErrorCode());

        double vx = wind.get(ValueLayout.JAVA_DOUBLE, 0);
        double vy = wind.get(ValueLayout.JAVA_DOUBLE, 8);
        double vz = wind.get(ValueLayout.JAVA_DOUBLE, 16);
        double stress = 0.5 * 1.225 * (vx * vx + vy * vy + vz * vz);   // ⟦动压 (Pa)|dynamic pressure (Pa)⟧
        if (!fractureMeshBodySetStress(world, buildings[b], stress))
            throw new IllegalStateException("stress: " + abiLastErrorCode());
    }

    // ⟦3. 施加：在每个动态体上施加风阻和冰雹冲量，位于步进之前|3. apply: wind drag and hail impulses on every dynamic body, before the step⟧
    if (disasterApplyForces(world, 1.225, 1.0, 4.0, dt, 1,
            outBodies.address(), outImpacts.address()) != 0)
        throw new IllegalStateException("apply: " + abiLastErrorCode());

    // ⟦4. 步进：积分、推进颗粒堆，并执行自动断裂路径|4. step: integrate, tick the pile, and run the automatic fracture paths⟧
    worldStep(world, dt);
    if (abiLastErrorCode() != 0)
        throw new IllegalStateException("step: " + abiLastErrorCode());

    // ⟦5. 步进后计数，然后让颗粒堆与这一帧新生的颗粒重新同步|5. count after the step, then re-sync the pile to the grains born this frame⟧
    int down = 0;
    for (int b = 0; b < 6; b++) {
        if (fractureMeshBodyIsFractured(world, buildings[b])) down++;
        if (abiLastErrorCode() != 0)
            throw new IllegalStateException("mesh " + buildings[b]);
    }
    if (down != collapsed) {
        collapsed = down;
        if (!softGranularEnableCollision(world, pile, 0.6, 1))   // ⟦每颗颗粒一个代理球|one proxy ball per grain⟧
            throw new IllegalStateException("coupling: " + abiLastErrorCode());
    }
}"##;

const CT_COUNT: &str = r##"// ⟦坍塌计数询问网格，从不使用刚体句柄|The collapse count asks the mesh, never a body handle⟧
int down = 0;
for (int b = 0; b < 6; b++) {
    boolean broken = fractureMeshBodyIsFractured(world, buildings[b]);
    if (abiLastErrorCode() != 0)          // ⟦对未知 id 也返回 false|false also answers for an unknown id⟧
        throw new IllegalStateException("mesh " + buildings[b] + ": " + abiLastErrorCode());
    if (broken) down++;
}

// ⟦两个施加计数器只描述本次调用：受到风力的刚体，以及|The two apply counters describe this call only: bodies that took wind, and⟧
// ⟦施加的冰雹冲量。它们反映负载而非坍塌：一旦|hail impulses delivered. They are load, not collapse: they jump once the⟧
// ⟦碎片和颗粒堆的代理体进入刚体循环，它们就会跃升|debris and the pile's proxy bodies enter the body loop⟧
int windy   = outBodies.get(ValueLayout.JAVA_INT, 0);
int impacts = outImpacts.get(ValueLayout.JAVA_INT, 0);

// ⟦碎片总数：六个网格送入颗粒堆的颗粒数|Debris total: the grains the six meshes routed into the pile⟧
long grains = softGranularParticleCount(world, pile);   // ⟦未知 id 返回 0xFFFFFFFF|0xFFFFFFFF for an unknown id⟧

// ⟦累积接触损伤是另一个以 N s 计的数；本页从不|Accumulated contact damage is a separate number in N s; this page never⟧
// ⟦启用自动路径，因此它保持创建时的值|enables the automatic path, so it keeps the value it was created with⟧
MemorySegment damage = arena.allocate(8);
if (!fractureMeshBodyGetImpactDamage(world, buildings[0], damage.address()))
    throw new IllegalStateException("damage: " + abiLastErrorCode());
double contactDamage = damage.get(ValueLayout.JAVA_DOUBLE, 0);

// ⟦你确实持有的刚体句柄：1 表示 Fixed，已销毁的句柄也回答 1|A body handle you do hold: 1 means Fixed, and a destroyed handle answers 1 too⟧
int status = rigidBodyGetStatus(world, ground);
int error  = abiLastErrorCode();       // ⟦0 = 已找到，3 = ERR_NOT_FOUND|0 = found, 3 = ERR_NOT_FOUND⟧"##;

const CT_DEAD: &str = r##"// ⟦断裂发生在帧间（trigger、setStress）或 world_step 内部|A break happens between frames (trigger, setStress) or inside world_step⟧
// ⟦（自动冲击损伤路径）：两种情况下源刚体都会被移除|(the automatic impact-damage path): either way the source body is removed⟧
if (fractureMeshBodyTrigger(world, buildings[2])) {
    // ⟦buildings[2] 背后的刚体已消失；其碎块是颗粒或碎片|the body behind buildings[2] is gone; its pieces are grains or fragments⟧
}

// ⟦网格 id 在断裂后仍存在；刚体句柄从未传到 Java|The mesh id survives the break; the body handle never reached Java⟧
boolean down = fractureMeshBodyIsFractured(world, buildings[2]);
if (abiLastErrorCode() != 0)
    throw new IllegalStateException("mesh: " + abiLastErrorCode());

// ⟦过期的刚体句柄回答 BodyStatus_Fixed (1) 并带 ERR_NOT_FOUND (3)；|A stale body handle answers BodyStatus_Fixed (1) with ERR_NOT_FOUND (3);⟧
// ⟦存活的固定刚体回答 1，且错误槽清零|a live fixed body answers 1 with the error slot cleared⟧
int status = rigidBodyGetStatus(world, ground);
if (status == 1 && abiLastErrorCode() == 3) {
    // ⟦已销毁：将它从数组移除，再也不读取|destroyed: drop it from the array and never read it again⟧
}

// ⟦在已销毁句柄上读取位姿会把 (0, 0, 0) 写入缓冲区并设置|A pose read on a destroyed handle writes (0, 0, 0) into the buffer and sets⟧
// ⟦错误槽；它不会保留旧位姿|the error slot; it does not leave the old pose in place⟧
MemorySegment pose = arena.allocate(24);
rigidBodyGetTranslationOut(world, ground, pose.address());
int why = abiLastErrorCode();                    // ⟦地面存活时为 0|0 while the ground is live⟧

// ⟦清理：移除地面及其附属碰撞体|Cleanup: remove the ground and the colliders attached to it⟧
if (!worldRemoveRigidBody(world, ground, 1))
    throw new IllegalStateException("remove: " + abiLastErrorCode());
int gone = rigidBodyGetStatus(world, ground);    // ⟦又是 1，而 why 现在是 3|1 again, and why is now 3⟧"##;

const CT_ALL: &str = r##"// ⟦完整的城市模拟：六个断裂网格、三个源、600 帧|The complete city simulation: six fracture meshes, three sources, 600 frames⟧
public static void main(String[] args) {
    System.load(args[0]);                                   // ⟦libmps.so / mps.dll / libmps.dylib|libmps.so / mps.dll / libmps.dylib⟧
    long world = worldCreate(0, -9.81, 0);

    try (Arena arena = Arena.ofConfined()) {
        // ⟦1. 地面、颗粒堆、材料和六栋建筑|1. Ground, pile, material and the six buildings⟧
        long ground = worldInsertRigidBody(world, rigidBodyBuilderBuild(rigidBodyBuilderCreate(1)));
        worldInsertColliderWithParent(world,
                colliderBuilderBuild(colliderBuilderCreateObb(0, -0.5, 0, 200, 0.5, 200, 0, 0, 0, 1)),
                ground);

        long pileId = softGranularCreate(world, 0, -9.81, 0, 0.6, 2.0e5, 40.0, 0.6, 0.2);
        if (pileId < 0) throw new IllegalStateException("pile: " + abiLastErrorCode());
        int pile = (int) pileId;

        MemorySegment material = arena.allocate(40);
        material.set(ValueLayout.JAVA_DOUBLE, 0, 30e9);     // ⟦youngs_modulus (Pa)|youngs_modulus (Pa)⟧
        material.set(ValueLayout.JAVA_DOUBLE, 8, 0.2);      // ⟦poisson_ratio|poisson_ratio⟧
        material.set(ValueLayout.JAVA_DOUBLE, 16, 1.0e6);   // ⟦fracture_toughness|fracture_toughness⟧
        material.set(ValueLayout.JAVA_DOUBLE, 24, 100.0);   // ⟦surface_energy|surface_energy⟧
        material.set(ValueLayout.JAVA_DOUBLE, 32, 400.0);   // ⟦density (kg/m3)|density (kg/m3)⟧

        MemorySegment seeds = arena.allocate(24L * 24);
        int[] buildings = new int[6];
        for (int b = 0; b < 6; b++) {
            double bx = -12.0 + (b % 3) * 12.0;
            double bz = -6.0 + (b / 3) * 12.0;

            int s = 0;
            for (int ix = 0; ix < 2; ix++)
                for (int iy = 0; iy < 4; iy++)
                    for (int iz = 0; iz < 3; iz++) {
                        seeds.set(ValueLayout.JAVA_DOUBLE, s * 24L,      -1.0 + ix * 2.0);
                        seeds.set(ValueLayout.JAVA_DOUBLE, s * 24L + 8,  -2.4 + iy * 1.6);
                        seeds.set(ValueLayout.JAVA_DOUBLE, s * 24L + 16, -1.2 + iz * 1.2);
                        s++;
                    }

            long raw = fractureMeshBodyCreateWithVoronoi(world,
                    1 /* ⟦Cuboid|Cuboid⟧ */, 2.0, 4.0, 2.0, 0,
                    bx, 4.0, bz,
                    -2.0, -4.0, -2.0, 2.0, 4.0, 2.0,
                    seeds.address(), 24, material.address(),
                    0 /* ⟦connect_fragments|connect_fragments⟧ */, 0.05 /* ⟦edge_shrink|edge_shrink⟧ */);
            if (raw == 0xFFFF_FFFFL)
                throw new IllegalStateException("building: " + abiLastErrorCode());
            buildings[b] = (int) raw;

            if (!fractureMeshBodySetTrigger(world, buildings[b], 1, 2_000.0))
                throw new IllegalStateException("trigger: " + abiLastErrorCode());
            if (!fractureMeshBodyLinkGranularDebris(world, buildings[b], pile, 2.0, 2_000.0, 0.6))
                throw new IllegalStateException("debris link: " + abiLastErrorCode());
        }

        // ⟦2. 三个源|2. The three sources⟧
        MemorySegment outId = arena.allocate(4);
        if (disasterAddTyphoon(world, 30_000, 0, 0, 45.0, 30_000.0,
                -8.0, 0, -3.0, 1.0, 0, 0, 0, outId.address()) != 0)
            throw new IllegalStateException("typhoon: " + abiLastErrorCode());
        int typhoon = outId.get(ValueLayout.JAVA_INT, 0);

        if (disasterAddTornado(world, 0, 0, 0, 80.0, 12.0, 600.0,
                4.0, 0, 0, 1.0, 0.35, outId.address()) != 0)
            throw new IllegalStateException("tornado: " + abiLastErrorCode());
        int tornado = outId.get(ValueLayout.JAVA_INT, 0);

        if (disasterAddHail(world, 0, 0, 0, 40.0, 400.0, 0.01, outId.address()) != 0)
            throw new IllegalStateException("hail: " + abiLastErrorCode());
        int hail = outId.get(ValueLayout.JAVA_INT, 0);

        // ⟦3. 帧循环|3. The frame loop⟧
        MemorySegment outBodies  = arena.allocate(4);
        MemorySegment outImpacts = arena.allocate(4);
        MemorySegment wind       = arena.allocate(24);
        double dt = 1.0 / 60.0;
        int collapsed = 0;

        for (int f = 0; f < 600; f++) {
            if (disasterAdvance(world, dt) != 0)
                throw new IllegalStateException("advance: " + abiLastErrorCode());

            for (int b = 0; b < 6; b++) {
                boolean broken = fractureMeshBodyIsFractured(world, buildings[b]);
                if (abiLastErrorCode() != 0)
                    throw new IllegalStateException("mesh " + buildings[b]);
                if (broken) continue;

                if (disasterSampleWind(world, -12.0 + (b % 3) * 12.0, 8.0, -6.0 + (b / 3) * 12.0,
                        wind.address()) != 0)
                    throw new IllegalStateException("wind: " + abiLastErrorCode());

                double vx = wind.get(ValueLayout.JAVA_DOUBLE, 0);
                double vy = wind.get(ValueLayout.JAVA_DOUBLE, 8);
                double vz = wind.get(ValueLayout.JAVA_DOUBLE, 16);
                if (!fractureMeshBodySetStress(world, buildings[b],
                        0.5 * 1.225 * (vx * vx + vy * vy + vz * vz)))
                    throw new IllegalStateException("stress: " + abiLastErrorCode());
            }

            if (disasterApplyForces(world, 1.225, 1.0, 4.0, dt, 1,
                    outBodies.address(), outImpacts.address()) != 0)
                throw new IllegalStateException("apply: " + abiLastErrorCode());

            worldStep(world, dt);
            if (abiLastErrorCode() != 0)
                throw new IllegalStateException("step: " + abiLastErrorCode());

            int down = 0;
            for (int b = 0; b < 6; b++) {
                if (fractureMeshBodyIsFractured(world, buildings[b])) down++;
                if (abiLastErrorCode() != 0)
                    throw new IllegalStateException("mesh " + buildings[b]);
            }
            if (down != collapsed) {
                collapsed = down;
                if (!softGranularEnableCollision(world, pile, 0.6, 1))
                    throw new IllegalStateException("coupling: " + abiLastErrorCode());
            }

            if (f % 120 == 0)
                System.out.printf("t=%5.1f s collapsed=%d grains=%3d windy=%3d hail=%4d%n",
                        f * dt, collapsed,
                        softGranularParticleCount(world, pile),
                        outBodies.get(ValueLayout.JAVA_INT, 0),
                        outImpacts.get(ValueLayout.JAVA_INT, 0));
        }

        // ⟦4. 汇总|4. The summary⟧
        int down = 0;
        for (int b = 0; b < 6; b++)
            if (fractureMeshBodyIsFractured(world, buildings[b])) down++;
        if (abiLastErrorCode() != 0)
            throw new IllegalStateException("mesh: " + abiLastErrorCode());
        System.out.printf("collapsed %d of 6, %d grains%n",
                down, softGranularParticleCount(world, pile));

        // ⟦5. 按依赖顺序拆除：网格、源、世界|5. Teardown in dependency order: meshes, sources, world⟧
        for (int b = 0; b < 6; b++)
            fractureMeshBodyRemove(world, buildings[b]);          // ⟦断裂后为空操作|a no-op after a break⟧
        if (disasterRemove(world, hail) != 0) throw new IllegalStateException("hail id");
        if (disasterRemove(world, tornado) != 0) throw new IllegalStateException("tornado id");
        if (disasterRemove(world, typhoon) != 0) throw new IllegalStateException("typhoon id");
    } finally {
        worldDestroy(world);
    }
}"##;

const CT_ALL_C: &str = r##"/* ⟦city.c -- 六座断裂网格建筑、一个颗粒堆和三个源。|city.c -- six fracture-mesh buildings, a granular pile and three sources.⟧
   ⟦构建：cc city.c -I crates/mps-core/include -L target/release -lmps -lm|Build: cc city.c -I crates/mps-core/include -L target/release -lmps -lm⟧ */
#include <stdint.h>
#include <stdio.h>

#include "rigid_body.h"

#define DT (1.0 / 60.0)

int main(void) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    uint32_t pile = 0, typhoon = 0, tornado = 0, hail = 0;
    uint32_t buildings[6];
    uint32_t out_bodies = 0, out_impacts = 0;
    struct Vec3 wind;
    int collapsed = 0;

    if (world == NULL) goto fail;

    /* ⟦1. 地面、颗粒堆、材料和六栋建筑。|1. Ground, pile, material and the six buildings.⟧ */
    RigidBodyHandleRaw ground =
        world_insert_rigid_body(world, rigid_body_builder_build(rigid_body_builder_create(1)));
    struct Obb slab = { { 0.0, -0.5, 0.0 }, { 200.0, 0.5, 200.0 }, { 0.0, 0.0, 0.0, 1.0 } };
    world_insert_collider_with_parent(
        world, collider_builder_build(collider_builder_create_obb(slab)), ground);

    pile = granular_create(world, (struct Vec3){ 0.0, -9.81, 0.0 },
                           0.6, 2.0e5, 40.0, 0.6, 0.2);
    if (pile == UINT32_MAX) goto fail;

    struct FractureMaterial material = { 30e9, 0.2, 1.0e6, 100.0, 400.0 };

    struct Vec3 seeds[24];
    for (int ix = 0; ix < 2; ix++)
        for (int iy = 0; iy < 4; iy++)
            for (int iz = 0; iz < 3; iz++) {
                int s = (ix * 4 + iy) * 3 + iz;
                seeds[s].x = -1.0 + ix * 2.0;
                seeds[s].y = -2.4 + iy * 1.6;
                seeds[s].z = -1.2 + iz * 1.2;
            }

    struct ShapeDesc shape = { 1 /* ⟦ShapeType_Cuboid|ShapeType_Cuboid⟧ */, 2.0, 4.0, 2.0, 0.0 };
    for (int b = 0; b < 6; b++) {
        double bx = -12.0 + (b % 3) * 12.0;
        double bz = -6.0 + (b / 3) * 12.0;

        buildings[b] = fracture_mesh_body_create_with_voronoi(
            world, shape, (struct Vec3){ bx, 4.0, bz },
            (struct Vec3){ -2.0, -4.0, -2.0 }, (struct Vec3){ 2.0, 4.0, 2.0 },
            seeds, 24, material, Bool_FALSE, 0.05);
        if (buildings[b] == UINT32_MAX) goto fail;

        if (!fracture_mesh_body_set_trigger(world, buildings[b], 1, 2000.0)._0) goto fail;
        if (!fracture_mesh_body_link_granular_debris(world, buildings[b], pile,
                                                     2.0, 2000.0, 0.6)._0)
            goto fail;
    }

    /* ⟦2. 三个源。|2. The three sources.⟧ */
    if (disaster_add_typhoon(world, (struct Vec3){ 30000.0, 0.0, 0.0 }, 45.0, 30000.0,
                             (struct Vec3){ -8.0, 0.0, -3.0 }, 1.0,
                             0.0, 0.0, 0.0, &typhoon) != ERR_OK)
        goto fail;
    if (disaster_add_tornado(world, (struct Vec3){ 0.0, 0.0, 0.0 }, 80.0, 12.0, 600.0,
                             (struct Vec3){ 4.0, 0.0, 0.0 }, 1.0, 0.35, &tornado) != ERR_OK)
        goto fail;
    if (disaster_add_hail(world, (struct Vec3){ 0.0, 0.0, 0.0 },
                          40.0, 400.0, 0.01, &hail) != ERR_OK)
        goto fail;

    /* ⟦3. 帧循环：每栋站立建筑处的风决定其应力。|3. The frame loop: the wind at each standing building sets its stress.⟧ */
    for (int f = 0; f < 600; f++) {
        if (disaster_advance(world, DT) != ERR_OK) goto fail;

        for (int b = 0; b < 6; b++) {
            if (fracture_mesh_body_is_fractured(world, buildings[b])._0) continue;

            if (disaster_sample_wind(world,
                                     (struct Vec3){ -12.0 + (b % 3) * 12.0, 8.0,
                                                    -6.0 + (b / 3) * 12.0 },
                                     &wind) != ERR_OK)
                goto fail;

            double q = 0.5 * 1.225 * (wind.x * wind.x + wind.y * wind.y + wind.z * wind.z);
            if (!fracture_mesh_body_set_stress(world, buildings[b], q)._0) goto fail;
        }

        if (disaster_apply_forces(world, 1.225, 1.0, 4.0, DT, Bool_TRUE,
                                  &out_bodies, &out_impacts) != ERR_OK)
            goto fail;
        world_step(world, DT);

        int down = 0;
        for (int b = 0; b < 6; b++)
            if (fracture_mesh_body_is_fractured(world, buildings[b])._0) down++;
        if (down != collapsed) {
            collapsed = down;
            if (!granular_enable_collision(world, pile, 0.6, Bool_TRUE)._0) goto fail;
        }

        if (f % 120 == 0)
            printf("t=%5.1f s collapsed=%d grains=%3u windy=%3u hail=%4u\n",
                   f * DT, collapsed, granular_particle_count(world, pile),
                   out_bodies, out_impacts);
    }

    /* ⟦4. 汇总。|4. The summary.⟧ */
    int down = 0;
    for (int b = 0; b < 6; b++)
        if (fracture_mesh_body_is_fractured(world, buildings[b])._0) down++;
    printf("collapsed %d of 6, %u grains\n", down, granular_particle_count(world, pile));

    /* ⟦5. 按依赖顺序拆除：网格、源、世界。|5. Teardown in dependency order: meshes, sources, world.⟧ */
    for (int b = 0; b < 6; b++)
        fracture_mesh_body_remove(world, buildings[b]);   /* ⟦断裂后为空操作|a no-op after a break⟧ */
    if (disaster_remove(world, hail) != ERR_OK) goto fail;
    if (disaster_remove(world, tornado) != ERR_OK) goto fail;
    if (disaster_remove(world, typhoon) != ERR_OK) goto fail;

    world_destroy(world);
    return 0;

fail:
    fprintf(stderr, "city: %s\n", last_error_message());
    if (world != NULL) world_destroy(world);
    return 1;
}"##;

const CT_ALL_FFM: &str = r##"// ⟦CityFfm.java -- 通过 java.lang.foreign 的同一模拟：六个断裂|CityFfm.java -- the same simulation through java.lang.foreign: six fracture⟧
// ⟦网格、三个源、600 帧，每个入口都通过其 C 符号名调用。|meshes, three sources, 600 frames, and every entry by its C symbol name.⟧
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

public final class CityFfm {
    private static final Linker LINKER = Linker.nativeLinker();

    private static final MemoryLayout VEC3 = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
    private static final MemoryLayout QUAT = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE);
    private static final MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);
    // ⟦struct Obb { Vec3 center; Vec3 half_extents; Quat rotation; }|struct Obb { Vec3 center; Vec3 half_extents; Quat rotation; }⟧
    private static final MemoryLayout OBB  = MemoryLayout.structLayout(VEC3, VEC3, QUAT);
    // ⟦struct ShapeDesc { uint32_t shape_type; double a, b, c, d; } -- 4 字节填充。|struct ShapeDesc { uint32_t shape_type; double a, b, c, d; } -- 4 pad bytes.⟧
    private static final MemoryLayout SHAPE = MemoryLayout.structLayout(
            JAVA_INT, MemoryLayout.paddingLayout(4), C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE);
    // ⟦struct FractureMaterial { double youngs, poisson, toughness, energy, density; }|struct FractureMaterial { double youngs, poisson, toughness, energy, density; }⟧
    private static final MemoryLayout MATERIAL = MemoryLayout.structLayout(
            C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE);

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
            MethodHandle bodyBuild   = down(lib, "rigid_body_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle bodyInsert  = down(lib, "world_insert_rigid_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle obbCreate   = down(lib, "collider_builder_create_obb",
                    FunctionDescriptor.of(ADDRESS, OBB));
            MethodHandle colliderBuild = down(lib, "collider_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle colliderInsert = down(lib, "world_insert_collider_with_parent",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS, JAVA_LONG));

            MethodHandle granularCreate   = down(lib, "granular_create",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, VEC3,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE));
            MethodHandle granularEnable   = down(lib, "granular_enable_collision",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, C_DOUBLE, BOOL));
            MethodHandle grainCount       = down(lib, "granular_particle_count",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT));

            // ⟦十个参数：形状、位置、断裂盒、一个 Vec3 种子|Ten parameters: the shape, the placement, the fracture box, a Vec3 seed⟧
            // ⟦数组、按值传入的材料，以及一字节的 connect 标志。|array, the material by value and the one-byte connect flag.⟧
            MethodHandle meshCreate = down(lib, "fracture_mesh_body_create_with_voronoi",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, SHAPE, VEC3, VEC3, VEC3,
                            ADDRESS, JAVA_INT, MATERIAL, BOOL, C_DOUBLE));
            MethodHandle meshTrigger = down(lib, "fracture_mesh_body_set_trigger",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_INT, C_DOUBLE));
            MethodHandle meshDebris = down(lib, "fracture_mesh_body_link_granular_debris",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_INT,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE));
            MethodHandle meshFractured = down(lib, "fracture_mesh_body_is_fractured",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT));
            MethodHandle meshStress = down(lib, "fracture_mesh_body_set_stress",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, C_DOUBLE));
            MethodHandle meshRemove = down(lib, "fracture_mesh_body_remove",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT));

            MethodHandle typhoon = down(lib, "disaster_add_typhoon",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, VEC3, C_DOUBLE, C_DOUBLE,
                            VEC3, C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE, ADDRESS));
            MethodHandle tornado = down(lib, "disaster_add_tornado",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, VEC3, C_DOUBLE, C_DOUBLE,
                            C_DOUBLE, VEC3, C_DOUBLE, C_DOUBLE, ADDRESS));
            MethodHandle hail = down(lib, "disaster_add_hail",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, VEC3,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE, ADDRESS));
            MethodHandle advance = down(lib, "disaster_advance",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, C_DOUBLE));
            MethodHandle apply = down(lib, "disaster_apply_forces",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE,
                            BOOL, ADDRESS, ADDRESS));
            MethodHandle sampleWind = down(lib, "disaster_sample_wind",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, VEC3, ADDRESS));
            MethodHandle disasterRemove = down(lib, "disaster_remove",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT));

            MemorySegment world = (MemorySegment) worldCreate.invokeExact(vec(arena, 0.0, -9.81, 0.0));
            if (world.address() == 0L) throw new IllegalStateException("world_create refused");
            try {
                // ⟦1. 地面、颗粒堆、材料和六栋建筑。|1. Ground, pile, material and the six buildings.⟧
                long ground = (long) bodyInsert.invokeExact(world,
                        (MemorySegment) bodyBuild.invokeExact(
                                (MemorySegment) bodyCreate.invokeExact(1)));   // ⟦BodyStatus_Fixed|BodyStatus_Fixed⟧
                colliderInsert.invokeExact(world,
                        (MemorySegment) colliderBuild.invokeExact(
                                (MemorySegment) obbCreate.invokeExact(
                                        obb(arena, 0, -0.5, 0, 200, 0.5, 200))),
                        ground);

                int pile = (int) granularCreate.invokeExact(world, vec(arena, 0, -9.81, 0),
                        0.6, 2.0e5, 40.0, 0.6, 0.2);
                if (pile < 0) throw new IllegalStateException("pile");

                MemorySegment material = arena.allocate(MATERIAL);
                material.set(C_DOUBLE, 0, 30e9);      // ⟦youngs_modulus (Pa)|youngs_modulus (Pa)⟧
                material.set(C_DOUBLE, 8, 0.2);       // ⟦poisson_ratio|poisson_ratio⟧
                material.set(C_DOUBLE, 16, 1.0e6);    // ⟦fracture_toughness|fracture_toughness⟧
                material.set(C_DOUBLE, 24, 100.0);    // ⟦surface_energy|surface_energy⟧
                material.set(C_DOUBLE, 32, 400.0);    // ⟦density (kg/m3)|density (kg/m3)⟧

                MemorySegment seeds = arena.allocate(24L * 24, 8);   // ⟦24 个 Vec3，每栋建筑复用|24 Vec3, reused per building⟧
                MemorySegment shape = arena.allocate(SHAPE);
                shape.set(JAVA_INT, 0, 1);            // ⟦ShapeType_Cuboid|ShapeType_Cuboid⟧
                shape.set(C_DOUBLE, 8, 2.0);          // ⟦半边长，位于补齐后的 u32 之后|half extents, after the padded u32⟧
                shape.set(C_DOUBLE, 16, 4.0);
                shape.set(C_DOUBLE, 24, 2.0);
                shape.set(C_DOUBLE, 32, 0.0);         // ⟦d 未使用|d is unused⟧

                MemorySegment noConnect = arena.allocate(BOOL);
                noConnect.set(JAVA_BYTE, 0, (byte) 0);   // ⟦connect_fragments 0|connect_fragments 0⟧

                int[] buildings = new int[6];
                for (int b = 0; b < 6; b++) {
                    double bx = -12.0 + (b % 3) * 12.0;
                    double bz = -6.0 + (b / 3) * 12.0;

                    int s = 0;
                    for (int ix = 0; ix < 2; ix++)
                        for (int iy = 0; iy < 4; iy++)
                            for (int iz = 0; iz < 3; iz++) {
                                seeds.set(C_DOUBLE, s * 24L, -1.0 + ix * 2.0);
                                seeds.set(C_DOUBLE, s * 24L + 8, -2.4 + iy * 1.6);
                                seeds.set(C_DOUBLE, s * 24L + 16, -1.2 + iz * 1.2);
                                s++;
                            }

                    int raw = (int) meshCreate.invokeExact(world, shape,
                            vec(arena, bx, 4.0, bz),
                            vec(arena, -2.0, -4.0, -2.0),
                            vec(arena, 2.0, 4.0, 2.0),
                            seeds, 24, material, noConnect, 0.05);
                    if (raw < 0)                     // ⟦0xFFFF_FFFF：创建被拒绝|0xFFFF_FFFF: the create was rejected⟧
                        throw new IllegalStateException("building");
                    buildings[b] = raw;              // ⟦稳定的网格 id，不是刚体句柄|the stable mesh id, not a body handle⟧

                    if (((MemorySegment) meshTrigger.invokeExact(arena, world, buildings[b],
                            1, 2_000.0)).get(JAVA_BYTE, 0) == 0)
                        throw new IllegalStateException("trigger");
                    if (((MemorySegment) meshDebris.invokeExact(arena, world, buildings[b], pile,
                            2.0, 2_000.0, 0.6)).get(JAVA_BYTE, 0) == 0)
                        throw new IllegalStateException("debris link");
                }

                // ⟦2. 三个源。|2. The three sources.⟧
                MemorySegment outId = arena.allocate(4);
                if ((byte) typhoon.invokeExact(world, vec(arena, 30_000, 0, 0), 45.0, 30_000.0,
                        vec(arena, -8.0, 0, -3.0), 1.0, 0.0, 0.0, 0.0, outId) != 0)
                    throw new IllegalStateException("typhoon");
                int typhoonId = outId.get(JAVA_INT, 0);

                if ((byte) tornado.invokeExact(world, vec(arena, 0, 0, 0), 80.0, 12.0, 600.0,
                        vec(arena, 4.0, 0, 0), 1.0, 0.35, outId) != 0)
                    throw new IllegalStateException("tornado");
                int tornadoId = outId.get(JAVA_INT, 0);

                if ((byte) hail.invokeExact(world, vec(arena, 0, 0, 0),
                        40.0, 400.0, 0.01, outId) != 0)
                    throw new IllegalStateException("hail");
                int hailId = outId.get(JAVA_INT, 0);

                // ⟦3. 帧循环。|3. The frame loop.⟧
                MemorySegment outBodies  = arena.allocate(4);
                MemorySegment outImpacts = arena.allocate(4);
                MemorySegment wind       = arena.allocate(VEC3);
                MemorySegment wake       = arena.allocate(BOOL);
                wake.set(JAVA_BYTE, 0, (byte) 1);
                double dt = 1.0 / 60.0;
                int collapsed = 0;

                for (int f = 0; f < 600; f++) {
                    if ((byte) advance.invokeExact(world, dt) != 0)
                        throw new IllegalStateException("advance");

                    for (int b = 0; b < 6; b++) {
                        boolean broken = ((MemorySegment) meshFractured.invokeExact(
                                arena, world, buildings[b])).get(JAVA_BYTE, 0) != 0;
                        if (broken) continue;        // ⟦过期的 id 也会得到 false|false also answers for a stale id⟧

                        if ((byte) sampleWind.invokeExact(world,
                                vec(arena, -12.0 + (b % 3) * 12.0, 8.0, -6.0 + (b / 3) * 12.0),
                                wind) != 0)
                            throw new IllegalStateException("wind");

                        double vx = wind.get(C_DOUBLE, 0);
                        double vy = wind.get(C_DOUBLE, 8);
                        double vz = wind.get(C_DOUBLE, 16);
                        if (((MemorySegment) meshStress.invokeExact(arena, world, buildings[b],
                                0.5 * 1.225 * (vx * vx + vy * vy + vz * vz))).get(JAVA_BYTE, 0) == 0)
                            throw new IllegalStateException("stress");
                    }

                    if ((byte) apply.invokeExact(world, 1.225, 1.0, 4.0, dt, wake,
                            outBodies, outImpacts) != 0)
                        throw new IllegalStateException("apply");

                    worldStep.invokeExact(world, dt);

                    int down = 0;
                    for (int b = 0; b < 6; b++)
                        if (((MemorySegment) meshFractured.invokeExact(arena, world, buildings[b]))
                                .get(JAVA_BYTE, 0) != 0) down++;
                    if (down != collapsed) {
                        collapsed = down;
                        if (((MemorySegment) granularEnable.invokeExact(arena, world, pile, 0.6, wake))
                                .get(JAVA_BYTE, 0) == 0)
                            throw new IllegalStateException("coupling");
                    }

                    if (f % 120 == 0)
                        System.out.printf("t=%5.1f s collapsed=%d grains=%3d windy=%3d hail=%4d%n",
                                f * dt, collapsed,
                                (int) grainCount.invokeExact(world, pile),
                                outBodies.get(JAVA_INT, 0),
                                outImpacts.get(JAVA_INT, 0));
                }

                // ⟦4. 汇总。|4. The summary.⟧
                int down = 0;
                for (int b = 0; b < 6; b++)
                    if (((MemorySegment) meshFractured.invokeExact(arena, world, buildings[b]))
                            .get(JAVA_BYTE, 0) != 0) down++;
                System.out.printf("collapsed %d of 6, %d grains%n",
                        down, (int) grainCount.invokeExact(world, pile));

                // ⟦5. 按依赖顺序拆除：网格、源、世界。|5. Teardown in dependency order: meshes, sources, world.⟧
                for (int b = 0; b < 6; b++)
                    meshRemove.invokeExact(arena, world, buildings[b]);   // ⟦断裂后为空操作|a no-op after a break⟧
                if ((byte) disasterRemove.invokeExact(world, hailId) != 0) throw new IllegalStateException("hail id");
                if ((byte) disasterRemove.invokeExact(world, tornadoId) != 0) throw new IllegalStateException("tornado id");
                if ((byte) disasterRemove.invokeExact(world, typhoonId) != 0) throw new IllegalStateException("typhoon id");
            } finally {
                worldDestroy.invokeExact(world);
            }
        }
    }
}"##;

const CT_ALL_RUST: &str = r##"// ⟦city.rs -- 通过公开 C ABI 的同一模拟：头文件值类型的 `#[repr(C)]` 镜像|city.rs -- the same simulation on the public C ABI: `#[repr(C)]` mirrors of⟧
// ⟦及其导出的 `unsafe extern "C"` 声明。|the header's value types and `unsafe extern "C"` declarations of its exports.⟧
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
const BOOL_FALSE: Bool = Bool { _0: 0 };

unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut c_void;
    fn world_destroy(world: *mut c_void);
    fn world_step(world: *mut c_void, delta_seconds: f64);

    fn rigid_body_builder_create(status: u32) -> *mut c_void;
    fn rigid_body_builder_set_translation(builder: *mut c_void, translation: Vec3);
    fn rigid_body_builder_build(builder: *mut c_void) -> *mut c_void;
    fn world_insert_rigid_body(world: *mut c_void, body: *mut c_void) -> u64;
    fn collider_builder_create_obb(obb: Obb) -> *mut c_void;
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
    fn granular_enable_collision(
        world: *mut c_void,
        id: u32,
        particle_radius: f64,
        enabled: Bool,
    ) -> Bool;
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
    fn fracture_mesh_body_set_trigger(world: *mut c_void, id: u32, mode: u32, threshold: f64)
        -> Bool;
    fn fracture_mesh_body_link_granular_debris(
        world: *mut c_void,
        id: u32,
        granular_id: u32,
        size_threshold: f64,
        grain_mass: f64,
        grain_radius: f64,
    ) -> Bool;
    fn fracture_mesh_body_is_fractured(world: *mut c_void, id: u32) -> Bool;
    fn fracture_mesh_body_set_stress(world: *mut c_void, id: u32, stress: f64) -> Bool;
    fn fracture_mesh_body_remove(world: *mut c_void, id: u32) -> Bool;

    fn disaster_add_typhoon(
        world: *mut c_void,
        center: Vec3,
        max_wind: f64,
        radius_max_wind: f64,
        translation: Vec3,
        spin: f64,
        inflow_fraction: f64,
        height_exponent: f64,
        reference_height: f64,
        out_id: *mut u32,
    ) -> u8;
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
    fn disaster_add_hail(
        world: *mut c_void,
        center: Vec3,
        radius: f64,
        intensity: f64,
        hail_radius: f64,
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

        // ⟦1. 地面、颗粒堆、材料和六栋建筑。|1. Ground, pile, material and the six buildings.⟧
        let ground = world_insert_rigid_body(
            world,
            rigid_body_builder_build(rigid_body_builder_create(1)), // ⟦BodyStatus_Fixed|BodyStatus_Fixed⟧
        );
        let slab = Obb {
            center: Vec3 { x: 0.0, y: -0.5, z: 0.0 },
            half_extents: Vec3 { x: 200.0, y: 0.5, z: 200.0 },
            rotation: Quat { i: 0.0, j: 0.0, k: 0.0, w: 1.0 },
        };
        world_insert_collider_with_parent(
            world,
            collider_builder_build(collider_builder_create_obb(slab)),
            ground,
        );

        let pile = granular_create(
            world,
            Vec3 { x: 0.0, y: -9.81, z: 0.0 },
            0.6,
            2.0e5,
            40.0,
            0.6,
            0.2,
        );
        if pile == u32::MAX {
            fail("pile");
        }

        let material = FractureMaterial {
            youngs_modulus: 30e9,
            poisson_ratio: 0.2,
            fracture_toughness: 1.0e6,
            surface_energy: 100.0,
            density: 400.0,
        };

        let mut seeds = [Vec3 { x: 0.0, y: 0.0, z: 0.0 }; 24];
        for ix in 0..2 {
            for iy in 0..4 {
                for iz in 0..3 {
                    seeds[(ix * 4 + iy) * 3 + iz] = Vec3 {
                        x: -1.0 + ix as f64 * 2.0,
                        y: -2.4 + iy as f64 * 1.6,
                        z: -1.2 + iz as f64 * 1.2,
                    };
                }
            }
        }

        let shape = ShapeDesc { shape_type: 1 /* ⟦Cuboid|Cuboid⟧ */, a: 2.0, b: 4.0, c: 2.0, d: 0.0 };
        let mut buildings = [0u32; 6];
        for b in 0..6 {
            let bx = -12.0 + (b % 3) as f64 * 12.0;
            let bz = -6.0 + (b / 3) as f64 * 12.0;

            buildings[b] = fracture_mesh_body_create_with_voronoi(
                world,
                shape,
                Vec3 { x: bx, y: 4.0, z: bz },
                Vec3 { x: -2.0, y: -4.0, z: -2.0 },
                Vec3 { x: 2.0, y: 4.0, z: 2.0 },
                seeds.as_ptr(),
                24,
                material,
                BOOL_FALSE, // ⟦connect_fragments|connect_fragments⟧
                0.05,       // ⟦edge_shrink|edge_shrink⟧
            );
            if buildings[b] == u32::MAX {
                fail("building");
            }

            if fracture_mesh_body_set_trigger(world, buildings[b], 1, 2_000.0)._0 == 0 {
                fail("trigger");
            }
            if fracture_mesh_body_link_granular_debris(
                world, buildings[b], pile, 2.0, 2_000.0, 0.6,
            )._0 == 0
            {
                fail("debris link");
            }
        }

        // ⟦2. 三个源。|2. The three sources.⟧
        let mut typhoon = 0u32;
        let mut tornado = 0u32;
        let mut hail = 0u32;
        if disaster_add_typhoon(
            world,
            Vec3 { x: 30_000.0, y: 0.0, z: 0.0 },
            45.0,
            30_000.0,
            Vec3 { x: -8.0, y: 0.0, z: -3.0 },
            1.0,
            0.0,
            0.0,
            0.0,
            &mut typhoon,
        ) != 0
        {
            fail("typhoon");
        }
        if disaster_add_tornado(
            world,
            Vec3 { x: 0.0, y: 0.0, z: 0.0 },
            80.0,
            12.0,
            600.0,
            Vec3 { x: 4.0, y: 0.0, z: 0.0 },
            1.0,
            0.35,
            &mut tornado,
        ) != 0
        {
            fail("tornado");
        }
        if disaster_add_hail(
            world,
            Vec3 { x: 0.0, y: 0.0, z: 0.0 },
            40.0,
            400.0,
            0.01,
            &mut hail,
        ) != 0
        {
            fail("hail");
        }

        // ⟦3. 帧循环：每栋站立建筑处的风决定其应力。|3. The frame loop: the wind at each standing building sets its stress.⟧
        let mut out_bodies = 0u32;
        let mut out_impacts = 0u32;
        let mut collapsed = 0usize;

        for f in 0..600 {
            if disaster_advance(world, DT) != 0 {
                fail("advance");
            }

            for b in 0..6 {
                if fracture_mesh_body_is_fractured(world, buildings[b])._0 != 0 {
                    continue; // ⟦过期的 id 也会得到 false|false also answers for a stale id⟧
                }

                let mut wind = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
                if disaster_sample_wind(
                    world,
                    Vec3 {
                        x: -12.0 + (b % 3) as f64 * 12.0,
                        y: 8.0,
                        z: -6.0 + (b / 3) as f64 * 12.0,
                    },
                    &mut wind,
                ) != 0
                {
                    fail("wind");
                }

                let q = 0.5 * 1.225 * (wind.x * wind.x + wind.y * wind.y + wind.z * wind.z);
                if fracture_mesh_body_set_stress(world, buildings[b], q)._0 == 0 {
                    fail("stress");
                }
            }

            if disaster_apply_forces(
                world,
                1.225,
                1.0,
                4.0,
                DT,
                BOOL_TRUE,
                &mut out_bodies,
                &mut out_impacts,
            ) != 0
            {
                fail("apply");
            }
            world_step(world, DT);

            let mut down = 0usize;
            for b in 0..6 {
                if fracture_mesh_body_is_fractured(world, buildings[b])._0 != 0 {
                    down += 1;
                }
            }
            if down != collapsed {
                collapsed = down;
                if granular_enable_collision(world, pile, 0.6, BOOL_TRUE)._0 == 0 {
                    fail("coupling");
                }
            }

            if f % 120 == 0 {
                println!(
                    "t={:5.1} s collapsed={collapsed} grains={:3} windy={out_bodies:3} \
                     hail={out_impacts:4}",
                    f as f64 * DT,
                    granular_particle_count(world, pile)
                );
            }
        }

        // ⟦4. 汇总。|4. The summary.⟧
        let mut down = 0usize;
        for b in 0..6 {
            if fracture_mesh_body_is_fractured(world, buildings[b])._0 != 0 {
                down += 1;
            }
        }
        println!(
            "collapsed {down} of 6, {} grains",
            granular_particle_count(world, pile)
        );

        // ⟦5. 按依赖顺序拆除：网格、源、世界。|5. Teardown in dependency order: meshes, sources, world.⟧
        for b in 0..6 {
            fracture_mesh_body_remove(world, buildings[b]); // ⟦断裂后为空操作|a no-op after a break⟧
        }
        if disaster_remove(world, hail) != 0 {
            fail("hail id");
        }
        if disaster_remove(world, tornado) != 0 {
            fail("tornado id");
        }
        if disaster_remove(world, typhoon) != 0 {
            fail("typhoon id");
        }

        world_destroy(world);
    }
}"##;

/// City tutorial — a block of fracture meshes hit by a typhoon, a tornado and a
/// hailstorm, with the debris routed into a granular body.
///
/// The prose is in `i18n/locales/*.ftl` (`ct-*`); the code lives in the
/// constants above so a snippet can never be mangled by the i18n pipeline.
pub fn CityTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-city", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("ct-tag") } }
                h1 { class: "page-title", { t!("ct-title") } }
                p { class: "page-desc", { t!("ct-desc") } }
            }
            div { class: "page-index", "T·37" }
        }

        // ── Opening ─────────────────────────────────────────────────────
        div { class: "section-card",
            p { class: "p-lead", { t!("ct-intro") } }
        }

        // ── 1. The block, the pile and the six meshes ───────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ct-s1-title") } }
            p { class: "p-lead", { t!("ct-s1-p1") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(CT_BLOCK) } } }
            }
            p { class: "p-muted", { t!("ct-s1-p2") } }
            p { class: "p-muted", { t!("ct-s1-p3") } }
        }

        // ── 2. The three sources and their parameters ───────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ct-s2-title") } }
            p { class: "p-lead", { t!("ct-s2-p1") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("ct-s2-h1") } }
                        th { { t!("ct-s2-h2") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("ct-s2-r1c1") } }
                            td { { t!("ct-s2-r1c2") } }
                        }
                        tr {
                            td { { t!("ct-s2-r2c1") } }
                            td { { t!("ct-s2-r2c2") } }
                        }
                        tr {
                            td { { t!("ct-s2-r3c1") } }
                            td { { t!("ct-s2-r3c2") } }
                        }
                        tr {
                            td { { t!("ct-s2-r4c1") } }
                            td { { t!("ct-s2-r4c2") } }
                        }
                        tr {
                            td { { t!("ct-s2-r5c1") } }
                            td { { t!("ct-s2-r5c2") } }
                        }
                        tr {
                            td { { t!("ct-s2-r6c1") } }
                            td { { t!("ct-s2-r6c2") } }
                        }
                        tr {
                            td { { t!("ct-s2-r7c1") } }
                            td { { t!("ct-s2-r7c2") } }
                        }
                        tr {
                            td { { t!("ct-s2-r8c1") } }
                            td { { t!("ct-s2-r8c2") } }
                        }
                        tr {
                            td { { t!("ct-s2-r9c1") } }
                            td { { t!("ct-s2-r9c2") } }
                        }
                    }
                }
            }
            p { class: "p-muted", { t!("ct-s2-p2") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(CT_SOURCES) } } }
            }
        }

        // ── 3. The frame order ──────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ct-s3-title") } }
            p { class: "p-lead", { t!("ct-s3-p1") } }
            p { class: "p-muted", { t!("ct-s3-p2") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(CT_FRAME) } } }
            }
            div { class: "callout-note",
                p { { t!("ct-s3-p3") } }
            }
            p { class: "p-muted", { t!("ct-s3-p4") } }
        }

        // ── 4. Counting what fell ───────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ct-s4-title") } }
            p { class: "p-lead", { t!("ct-s4-p1") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(CT_COUNT) } } }
            }
            p { class: "p-muted", { t!("ct-s4-p2") } }
            p { class: "p-muted", { t!("ct-s4-p3") } }
        }

        // ── 5. When a body dies mid-frame ───────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ct-s5-title") } }
            p { class: "p-lead", { t!("ct-s5-p1") } }
            p { class: "p-muted", { t!("ct-s5-p2") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(CT_DEAD) } } }
            }
            p { class: "p-muted", { t!("ct-s5-p3") } }
            div { class: "callout-note",
                p { { t!("ct-s5-p4") } }
            }
        }

        // ── 6. The complete simulation ──────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ct-s6-title") } }
            p { class: "p-lead", { t!("ct-s6-p1") } }
            // Four frames: the C ABI is the reference, the JNI and FFM hosts
            // reach the same exports, and the Rust host links them directly.
            div { class: "code-lang-group",
                pre { "data-lang": "c", code { { crate::code_loc::loc(CT_ALL_C) } } }
                pre { "data-lang": "jni", code { { crate::code_loc::loc(CT_ALL) } } }
                pre { "data-lang": "ffm", code { { crate::code_loc::loc(CT_ALL_FFM) } } }
                pre { "data-lang": "rust", code { { crate::code_loc::loc(CT_ALL_RUST) } } }
            }
            p { class: "p-muted", { t!("ct-s6-p2") } }
        }

        }
    }
}
