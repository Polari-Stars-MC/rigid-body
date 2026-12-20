use dioxus::prelude::*;
use dioxus_i18n::t;

// The snippets stay in module-level constants, never in an `rsx!` string
// literal: a literal inside `rsx!` is parsed as a format string, so a brace in
// Java would start an interpolation. Every symbol below is a published entry of
// the C header and of the JNI surface, and every phase number was chosen to be
// a whole second at 60 frames per second.

const TL_CLOCK: &str = r##"// ⟦Java -- 整个时间线是帧号的函数。|Java -- the whole timeline is a function of the frame number.⟧
static final int FPS = 60;                 // ⟦1/60 s 是合法的 worldStep 步长|1/60 s is a legal worldStep step⟧
static final double DT = 1.0 / FPS;
static final int END = 81 * FPS;           // ⟦最后一帧；报告在其后运行|the last frame; the report runs after it⟧

static final int CLEAR_END    = 9 * FPS;   // ⟦0.0 .. 9.0 s：晴朗天气|0.0 .. 9.0 s: clear weather⟧
static final int TYPHOON_END  = 33 * FPS;  // ⟦9.0 .. 33.0 s：台风|9.0 .. 33.0 s: typhoon⟧
static final int STORM_END    = 57 * FPS;  // ⟦33.0 .. 57.0 s：龙卷风与冰雹|33.0 .. 57.0 s: tornado and hail⟧
static final int ERUPTION_END = 75 * FPS;  // ⟦57.0 .. 75.0 s：喷发|57.0 .. 75.0 s: eruption⟧
                                           // ⟦75.0 .. 81.0 s：清理|75.0 .. 81.0 s: cleanup⟧

enum Phase { CLEAR, TYPHOON, STORM, ERUPTION, CLEANUP, REPORT }

static Phase phaseAt(int frame) {
    if (frame < CLEAR_END)    return Phase.CLEAR;
    if (frame < TYPHOON_END)  return Phase.TYPHOON;
    if (frame < STORM_END)    return Phase.STORM;
    if (frame < ERUPTION_END) return Phase.ERUPTION;
    if (frame < END)          return Phase.CLEANUP;
    return Phase.REPORT;
}"##;

const TL_SOURCES: &str = r##"// ⟦Java -- 源 ID：稠密的 u32 ID 从 0 开始，因此 -1 表示“未注册”。|Java -- source ids: dense u32 ids start at 0, so -1 means "not registered".⟧
static int typhoon = -1, tornado = -1, hail = -1, volcano = -1;
static MemorySegment outId;                                  // ⟦一个 u32，每次添加都复用|one u32, reused by every add⟧

static long phaseWind, phaseHail, phaseBombs, phaseMelted;   // ⟦仅本阶段|this phase only⟧

// ⟦在阶段开始时添加。每次注册成功时返回 0 表示 ERR_OK，并写入|Add at the phase start. Each registration returns 0 for ERR_OK and writes⟧
// ⟦稳定 ID 到 outId。|the stable id to outId.⟧
static void enter(Phase phase) {
    phaseWind = phaseHail = phaseBombs = phaseMelted = 0;
    switch (phase) {
        case TYPHOON:
            if (disasterAddTyphoon(world, 30_000, 0, 0,
                    45.0, 30_000.0,        // ⟦max_wind（m/s），radius_max_wind（m）|max_wind (m/s), radius_max_wind (m)⟧
                    -8.0, 0, -3.0,         // ⟦风眼向西南偏西漂移（m/s）|the eye drifts west-southwest (m/s)⟧
                    1.0, 0, 0, 0,          // ⟦旋转，然后是三个模型默认值|spin, then the three model defaults⟧
                    outId.address()) != 0)
                throw new IllegalStateException("typhoon: " + abiLastErrorCode());
            typhoon = outId.get(ValueLayout.JAVA_INT, 0);
            if (!fractureMeshBodyTrigger(world, huts[0]))
                throw new IllegalStateException("hut 0: " + abiLastErrorCode());
            break;

        case STORM:
            if (disasterAddTornado(world, -30, 0, 0,
                    80.0, 12.0, 600.0,     // ⟦max_wind、core_radius、top_height|max_wind, core_radius, top_height⟧
                    3.0, 0, 0,             // ⟦它以 3 m/s 向东穿过街区|it crosses the block at 3 m/s east⟧
                    1.0, 0.35,             // ⟦旋转，上升气流比例|spin, updraft fraction⟧
                    outId.address()) != 0)
                throw new IllegalStateException("tornado: " + abiLastErrorCode());
            tornado = outId.get(ValueLayout.JAVA_INT, 0);
            if (disasterAddHail(world, 0, 0, 0,
                    200.0, 400.0, 0.01,    // ⟦半径（m），强度，hail_radius（m）|radius (m), intensity, hail_radius (m)⟧
                    outId.address()) != 0)
                throw new IllegalStateException("hail: " + abiLastErrorCode());
            hail = outId.get(ValueLayout.JAVA_INT, 0);
            if (!fractureMeshBodyTrigger(world, huts[1]))
                throw new IllegalStateException("hut 1: " + abiLastErrorCode());
            break;

        case ERUPTION:
            if (volcanoAdd(world, 0, 0, 0,
                    500.0, 5_000.0, 60.0,  // ⟦烟柱半径、高度、上升气流（m/s）|plume radius, height, updraft (m/s)⟧
                    0.0,                   // ⟦0 选择玄武岩的 1473.15 K|0 selects the basaltic 1473.15 K⟧
                    3.0,                   // ⟦喷射率：每秒炸弹数|ejecta rate: bombs per second⟧
                    outId.address()) != 0)
                throw new IllegalStateException("volcano: " + abiLastErrorCode());
            volcano = outId.get(ValueLayout.JAVA_INT, 0);
            if (!fractureMeshBodyTrigger(world, huts[2]))
                throw new IllegalStateException("hut 2: " + abiLastErrorCode());
            break;

        default:
            break;                         // ⟦CLEAR、CLEANUP 和 REPORT 不添加任何内容|CLEAR, CLEANUP and REPORT add nothing⟧
    }
}

// ⟦在阶段结束时移除，打印阶段总计，并清空 ID，使第二次|Remove at the phase end, print the phase total, and clear the id so a second⟧
// ⟦移除永远不会两次看到同一个有效 ID。|remove can never see a live id twice.⟧
static void leave(Phase phase) {
    System.out.printf("phase %-8s wind=%d hail=%d bombs=%d melted=%d fractured=%d/%d grains=%d%n",
            phase, phaseWind, phaseHail, phaseBombs, phaseMelted,
            fracturedCount(), huts.length, grainCount());
    switch (phase) {
        case TYPHOON:
            typhoon = removeDisaster(typhoon);
            break;
        case STORM:
            tornado = removeDisaster(tornado);
            hail    = removeDisaster(hail);
            break;
        case ERUPTION:
            if (volcanoRemove(world, volcano) != 0)
                throw new IllegalStateException("volcano remove: " + abiLastErrorCode());
            volcano = -1;
            break;
        default:
            break;                         // ⟦没有注册任何内容|nothing was registered⟧
    }
}

static int removeDisaster(int id) {
    if (id < 0) return -1;                 // ⟦本阶段未注册|not registered in this phase⟧
    if (disasterRemove(world, id) != 0)    // ⟦0 = ERR_OK，3 = 过期 ID|0 = ERR_OK, 3 = stale id⟧
        throw new IllegalStateException("disaster remove: " + abiLastErrorCode());
    return -1;
}"##;

const TL_WRECK: &str = r##"// ⟦Java -- 场景：地面、颗粒堆、见证球、三座碎裂小屋。|Java -- the set: ground, pile, witness, three fracture huts.⟧
static void buildScene(Arena arena) {
    long ground = worldInsertRigidBody(world, rigidBodyBuilderBuild(rigidBodyBuilderCreate(1)));
    worldInsertColliderWithParent(world,
            colliderBuilderBuild(colliderBuilderCreateObb(0, -0.5, 0, 100, 0.5, 100, 0, 0, 0, 1)),
            ground);

    // ⟦每一块碎片共用一个 DEM 堆：重力 (0, -9.81, 0)，0.25 m 颗粒。|One DEM pile for every piece: gravity (0, -9.81, 0), 0.25 m grains.⟧
    long pileRaw = softGranularCreate(world, 0, -9.81, 0, 0.25, 2.0e5, 40.0, 0.6, 0.2);
    if (pileRaw < 0) throw new IllegalStateException("pile: " + abiLastErrorCode());
    pile = (int) pileRaw;

    // ⟦见证物：一个 1 m 的石球，距喷口 8 m，位于烟柱内。|The witness: a 1 m stone sphere 8 m from the vent, inside the plume.⟧
    long wb = rigidBodyBuilderCreate(0);                   // ⟦0 = BodyStatus_Dynamic|0 = BodyStatus_Dynamic⟧
    rigidBodyBuilderSetTranslation(wb, 0, 1, 8);
    witness = worldInsertRigidBody(world, rigidBodyBuilderBuild(wb));
    long sphere = colliderBuilderCreateSphere(0, 0, 0, 1.0);
    colliderBuilderSetDensity(sphere, 2700.0);             // ⟦kg/m3|kg/m3⟧
    worldInsertColliderWithParent(world, colliderBuilderBuild(sphere), witness);

    // ⟦FractureMaterial 是五个 f64 槽位，按此顺序排列。|FractureMaterial is five f64 slots, in this order.⟧
    MemorySegment material = arena.allocate(40);
    material.set(ValueLayout.JAVA_DOUBLE, 0, 30e9);        // ⟦youngs_modulus (Pa)|youngs_modulus (Pa)⟧
    material.set(ValueLayout.JAVA_DOUBLE, 8, 0.2);         // ⟦poisson_ratio|poisson_ratio⟧
    material.set(ValueLayout.JAVA_DOUBLE, 16, 1.0e6);      // ⟦fracture_toughness|fracture_toughness⟧
    material.set(ValueLayout.JAVA_DOUBLE, 24, 100.0);      // ⟦surface_energy|surface_energy⟧
    material.set(ValueLayout.JAVA_DOUBLE, 32, 2700.0);     // ⟦density (kg/m3)|density (kg/m3)⟧

    // ⟦局部盒体内 2 x 2 x 2 晶格上的八个种子点。|Eight seeds on a 2 x 2 x 2 lattice inside the local box.⟧
    MemorySegment seeds = arena.allocate(8 * 24L);
    int s = 0;
    for (int ix = 0; ix < 2; ix++)
        for (int iy = 0; iy < 2; iy++)
            for (int iz = 0; iz < 2; iz++) {
                seeds.set(ValueLayout.JAVA_DOUBLE, s * 24L,      -0.25 + ix * 0.5);
                seeds.set(ValueLayout.JAVA_DOUBLE, s * 24L + 8,  -0.3 + iy * 0.6);
                seeds.set(ValueLayout.JAVA_DOUBLE, s * 24L + 16, -0.25 + iz * 0.5);
                s++;
            }

    for (int i = 0; i < huts.length; i++) {
        long raw = fractureMeshBodyCreateWithVoronoi(world,
                1 /* ⟦ShapeType_Cuboid|ShapeType_Cuboid⟧ */, 0.5, 0.6, 0.5, 0,    // ⟦半尺寸；d 未使用|half extents; d unused⟧
                -3.0 + i * 3.0, 0.6, 0,                        // ⟦中心：底面位于 y = 0|centre: base at y = 0⟧
                -0.5, -0.6, -0.5, 0.5, 0.6, 0.5,               // ⟦碎裂盒，局部空间|fracture box, local space⟧
                seeds.address(), 8, material.address(),
                0 /* ⟦connect_fragments|connect_fragments⟧ */, 0.05 /* ⟦edge_shrink|edge_shrink⟧ */);
        if (raw == 0xFFFF_FFFFL)                               // ⟦u32::MAX：被拒绝|u32::MAX: rejected⟧
            throw new IllegalStateException("hut " + i + ": " + abiLastErrorCode());
        huts[i] = (int) raw;

        // ⟦每一片的最大半尺寸都小于 1 m，因此它会成为一颗颗粒|Every piece is below 1 m of largest half-extent, so it becomes a grain⟧
        // ⟦进入堆中，而不是独立的刚体碎片。|in the pile instead of an independent rigid fragment body.⟧
        if (!fractureMeshBodyLinkGranularDebris(world, huts[i], pile, 1.0, 50.0, 0.25))
            throw new IllegalStateException("debris link: " + abiLastErrorCode());
    }
}

// ⟦报告的两项残骸读取：碎裂标志按网格 ID 查询，而|The report's two wreckage reads: the fracture flag is asked by mesh id, and⟧
// ⟦颗粒堆以 u32 粒子数作答（未知 ID 为 0xFFFFFFFF）。|the pile answers with a u32 particle count (0xFFFFFFFF for an unknown id).⟧
static int fracturedCount() {
    int n = 0;
    for (int mesh : huts) {
        boolean broken = fractureMeshBodyIsFractured(world, mesh);
        if (abiLastErrorCode() != 0)              // ⟦过期 ID 也会回答 false|false also answers for a stale id⟧
            throw new IllegalStateException("mesh " + mesh + ": " + abiLastErrorCode());
        if (broken) n++;
    }
    return n;
}

static long grainCount() {
    return softGranularParticleCount(world, pile);
}"##;

const TL_STEP: &str = r##"// ⟦Java -- 一帧：两族模块先推进，然后世界步进。|Java -- one frame: both families are ticked, then the world steps.⟧
static void step() {
    if (disasterAdvance(world, DT) != 0)
        throw new IllegalStateException("advance: " + abiLastErrorCode());
    if (disasterApplyForces(world, 1.225, 1.0, 4.0, DT, 1,
            outBodies.address(), outImpacts.address()) != 0)
        throw new IllegalStateException("apply: " + abiLastErrorCode());

    if (volcanoAdvance(world, DT) != 0)
        throw new IllegalStateException("volcano advance: " + abiLastErrorCode());
    if (volcanoApply(world, DT,
            1_200.0,                        // ⟦熔点（K）|melt point (K)⟧
            0.2,                            // ⟦两倍过热度下的熔化率，每秒|melt rate at twice the superheat, per second⟧
            0.8,                            // ⟦热交换率（1/s）|heat exchange rate (1/s)⟧
            1,                              // ⟦唤醒|wake up⟧
            bombCount.address(), meltedOut.address(), 8, meltedOutCount.address()) != 0)
        throw new IllegalStateException("volcano apply: " + abiLastErrorCode());

    worldStep(world, DT);
    if (abiLastErrorCode() != 0)
        throw new IllegalStateException("step: " + abiLastErrorCode());

    // ⟦步进后读取计数器：状态和计数描述同一帧。|Read the counters after the step: state and counts describe the same frame.⟧
    long wind  = Integer.toUnsignedLong(outBodies.get(ValueLayout.JAVA_INT, 0));
    long hail  = Integer.toUnsignedLong(outImpacts.get(ValueLayout.JAVA_INT, 0));
    long bombs = Integer.toUnsignedLong(bombCount.get(ValueLayout.JAVA_INT, 0));
    long melt  = Integer.toUnsignedLong(meltedOutCount.get(ValueLayout.JAVA_INT, 0));
    phaseWind  += wind;   allWind  += wind;
    phaseHail  += hail;   allHail  += hail;
    phaseBombs += bombs;  allBombs += bombs;
    phaseMelted += melt;  allMelted += melt;
}"##;

const TL_REPORT: &str = r##"// ⟦Java -- 报告是只读的：它从不注册、移除或步进。|Java -- the report is read-only: it never registers, removes or steps.⟧
static void report(Arena arena) {
    int fractured = fracturedCount();
    long grains = grainCount();

    MemorySegment pose = arena.allocate(24);   // ⟦Vec3 = 3 个 f64|Vec3 = 3 x f64⟧
    MemorySegment vel  = arena.allocate(24);
    MemorySegment temp = arena.allocate(8);    // ⟦f64，开尔文|f64, kelvin⟧

    rigidBodyGetTranslationOut(world, witness, pose.address());
    rigidBodyGetLinvelOut(world, witness, vel.address());
    double mass = rigidBodyGetMass(world, witness);

    // ⟦最后读取状态：有效句柄会清除错误槽，失效句柄|Read the status last: a live handle clears the error slot, a dead one⟧
    // ⟦报告 Fixed（1），并留下 ERR_NOT_FOUND（3）。|reports Fixed (1) and leaves ERR_NOT_FOUND (3) behind.⟧
    int status = rigidBodyGetStatus(world, witness);   // ⟦0 = BodyStatus_Dynamic|0 = BodyStatus_Dynamic⟧
    int why = abiLastErrorCode();

    // ⟦热状态比源更持久：volcanoRemove 会保留它，因此这里|The thermal state outlives the source: volcanoRemove keeps it, so this⟧
    // ⟦在喷发阶段结束后仍回答 ERR_OK。|still answers ERR_OK after the eruption phase ended.⟧
    int thermal = volcanoBodyTemperature(world, witness, temp.address());

    System.out.printf("fractured %d/%d, grains %d, wind %d, hail %d, bombs %d, melted %d%n",
            fractured, huts.length, grains, allWind, allHail, allBombs, allMelted);
    System.out.printf("witness (%.2f, %.2f, %.2f) m, speed %.2f m/s, mass %.1f kg, status %d, err %d%n",
            pose.get(ValueLayout.JAVA_DOUBLE, 0),
            pose.get(ValueLayout.JAVA_DOUBLE, 8),
            pose.get(ValueLayout.JAVA_DOUBLE, 16),
            Math.hypot(Math.hypot(
                    vel.get(ValueLayout.JAVA_DOUBLE, 0),
                    vel.get(ValueLayout.JAVA_DOUBLE, 8)),
                    vel.get(ValueLayout.JAVA_DOUBLE, 16)),
            mass, status, why);
    if (thermal == 0)
        System.out.printf("witness temperature %.1f K%n",
                temp.get(ValueLayout.JAVA_DOUBLE, 0));
}"##;

const TL_ALL: &str = r##"// ⟦整个时间线的单个程序：场景、状态机、每帧两个模块、|One program for the whole timeline: set, state machine, two modules per⟧
// ⟦清理以及一份只读报告。|frame, cleanup and a read-only report.⟧
package org.polaris2023.tutorial;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class Timeline {
    static final int FPS = 60;
    static final double DT = 1.0 / FPS;
    static final int END = 81 * FPS;

    static final int CLEAR_END    = 9 * FPS;
    static final int TYPHOON_END  = 33 * FPS;
    static final int STORM_END    = 57 * FPS;
    static final int ERUPTION_END = 75 * FPS;

    enum Phase { CLEAR, TYPHOON, STORM, ERUPTION, CLEANUP, REPORT }

    static long world;
    static int pile;
    static long witness;
    static final int[] huts = new int[3];

    static int typhoon = -1, tornado = -1, hail = -1, volcano = -1;

    static MemorySegment outId, outBodies, outImpacts, bombCount, meltedOut, meltedOutCount;
    static long phaseWind, phaseHail, phaseBombs, phaseMelted;
    static long allWind, allHail, allBombs, allMelted;

    public static void main(String[] args) {
        System.load(args[0]);                       // ⟦libmps.so / mps.dll / libmps.dylib|libmps.so / mps.dll / libmps.dylib⟧
        world = worldCreate(0, -9.81, 0);
        if (world == 0)
            throw new IllegalStateException("worldCreate: " + abiLastErrorCode());

        try (Arena arena = Arena.ofConfined()) {
            outId          = arena.allocate(4);
            outBodies      = arena.allocate(4);
            outImpacts     = arena.allocate(4);
            bombCount      = arena.allocate(4);
            meltedOut      = arena.allocate(8 * 8L);   // ⟦最多 8 个原始句柄|up to 8 raw handles⟧
            meltedOutCount = arena.allocate(4);

            buildScene(arena);

            Phase phase = Phase.CLEAR;
            enter(phase);
            for (int frame = 0; frame < END; frame++) {
                Phase next = phaseAt(frame);
                if (next != phase) {
                    leave(phase);                   // ⟦在旧阶段结束时移除|remove at the old phase's end⟧
                    enter(next);                    // ⟦在新阶段开始时添加|add at the new phase's start⟧
                    phase = next;
                }
                step();
            }
            leave(phase);                           // ⟦清理阶段在 END 结束|the cleanup phase ends at END⟧

            report(arena);
        } finally {
            for (int mesh : huts)
                fractureMeshBodyRemove(world, mesh);   // ⟦break 后是空操作|a no-op after a break⟧
            worldDestroy(world);
        }
    }

    static Phase phaseAt(int frame) {
        if (frame < CLEAR_END)    return Phase.CLEAR;
        if (frame < TYPHOON_END)  return Phase.TYPHOON;
        if (frame < STORM_END)    return Phase.STORM;
        if (frame < ERUPTION_END) return Phase.ERUPTION;
        if (frame < END)          return Phase.CLEANUP;
        return Phase.REPORT;
    }

    static void buildScene(Arena arena) {
        long ground = worldInsertRigidBody(world, rigidBodyBuilderBuild(rigidBodyBuilderCreate(1)));
        worldInsertColliderWithParent(world,
                colliderBuilderBuild(colliderBuilderCreateObb(0, -0.5, 0, 100, 0.5, 100, 0, 0, 0, 1)),
                ground);

        long pileRaw = softGranularCreate(world, 0, -9.81, 0, 0.25, 2.0e5, 40.0, 0.6, 0.2);
        if (pileRaw < 0) throw new IllegalStateException("pile: " + abiLastErrorCode());
        pile = (int) pileRaw;

        long wb = rigidBodyBuilderCreate(0);
        rigidBodyBuilderSetTranslation(wb, 0, 1, 8);
        witness = worldInsertRigidBody(world, rigidBodyBuilderBuild(wb));
        long sphere = colliderBuilderCreateSphere(0, 0, 0, 1.0);
        colliderBuilderSetDensity(sphere, 2700.0);
        worldInsertColliderWithParent(world, colliderBuilderBuild(sphere), witness);

        MemorySegment material = arena.allocate(40);
        material.set(ValueLayout.JAVA_DOUBLE, 0, 30e9);    // ⟦youngs_modulus (Pa)|youngs_modulus (Pa)⟧
        material.set(ValueLayout.JAVA_DOUBLE, 8, 0.2);     // ⟦poisson_ratio|poisson_ratio⟧
        material.set(ValueLayout.JAVA_DOUBLE, 16, 1.0e6);  // ⟦fracture_toughness|fracture_toughness⟧
        material.set(ValueLayout.JAVA_DOUBLE, 24, 100.0);  // ⟦surface_energy|surface_energy⟧
        material.set(ValueLayout.JAVA_DOUBLE, 32, 2700.0); // ⟦density (kg/m3)|density (kg/m3)⟧

        MemorySegment seeds = arena.allocate(8 * 24L);
        int s = 0;
        for (int ix = 0; ix < 2; ix++)
            for (int iy = 0; iy < 2; iy++)
                for (int iz = 0; iz < 2; iz++) {
                    seeds.set(ValueLayout.JAVA_DOUBLE, s * 24L,      -0.25 + ix * 0.5);
                    seeds.set(ValueLayout.JAVA_DOUBLE, s * 24L + 8,  -0.3 + iy * 0.6);
                    seeds.set(ValueLayout.JAVA_DOUBLE, s * 24L + 16, -0.25 + iz * 0.5);
                    s++;
                }

        for (int i = 0; i < huts.length; i++) {
            long raw = fractureMeshBodyCreateWithVoronoi(world,
                    1 /* ⟦ShapeType_Cuboid|ShapeType_Cuboid⟧ */, 0.5, 0.6, 0.5, 0,
                    -3.0 + i * 3.0, 0.6, 0,
                    -0.5, -0.6, -0.5, 0.5, 0.6, 0.5,
                    seeds.address(), 8, material.address(),
                    0 /* ⟦connect_fragments|connect_fragments⟧ */, 0.05 /* ⟦edge_shrink|edge_shrink⟧ */);
            if (raw == 0xFFFF_FFFFL)
                throw new IllegalStateException("hut " + i + ": " + abiLastErrorCode());
            huts[i] = (int) raw;

            if (!fractureMeshBodyLinkGranularDebris(world, huts[i], pile, 1.0, 50.0, 0.25))
                throw new IllegalStateException("debris link: " + abiLastErrorCode());
        }
    }

    static void enter(Phase phase) {
        phaseWind = phaseHail = phaseBombs = phaseMelted = 0;
        switch (phase) {
            case TYPHOON:
                if (disasterAddTyphoon(world, 30_000, 0, 0, 45.0, 30_000.0,
                        -8.0, 0, -3.0, 1.0, 0, 0, 0, outId.address()) != 0)
                    throw new IllegalStateException("typhoon: " + abiLastErrorCode());
                typhoon = outId.get(ValueLayout.JAVA_INT, 0);
                if (!fractureMeshBodyTrigger(world, huts[0]))
                    throw new IllegalStateException("hut 0: " + abiLastErrorCode());
                break;

            case STORM:
                if (disasterAddTornado(world, -30, 0, 0, 80.0, 12.0, 600.0,
                        3.0, 0, 0, 1.0, 0.35, outId.address()) != 0)
                    throw new IllegalStateException("tornado: " + abiLastErrorCode());
                tornado = outId.get(ValueLayout.JAVA_INT, 0);
                if (disasterAddHail(world, 0, 0, 0, 200.0, 400.0, 0.01,
                        outId.address()) != 0)
                    throw new IllegalStateException("hail: " + abiLastErrorCode());
                hail = outId.get(ValueLayout.JAVA_INT, 0);
                if (!fractureMeshBodyTrigger(world, huts[1]))
                    throw new IllegalStateException("hut 1: " + abiLastErrorCode());
                break;

            case ERUPTION:
                if (volcanoAdd(world, 0, 0, 0, 500.0, 5_000.0, 60.0, 0.0, 3.0,
                        outId.address()) != 0)
                    throw new IllegalStateException("volcano: " + abiLastErrorCode());
                volcano = outId.get(ValueLayout.JAVA_INT, 0);
                if (!fractureMeshBodyTrigger(world, huts[2]))
                    throw new IllegalStateException("hut 2: " + abiLastErrorCode());
                break;

            default:
                break;
        }
    }

    static void leave(Phase phase) {
        System.out.printf("phase %-8s wind=%d hail=%d bombs=%d melted=%d fractured=%d/%d grains=%d%n",
                phase, phaseWind, phaseHail, phaseBombs, phaseMelted,
                fracturedCount(), huts.length, grainCount());
        switch (phase) {
            case TYPHOON:
                typhoon = removeDisaster(typhoon);
                break;
            case STORM:
                tornado = removeDisaster(tornado);
                hail    = removeDisaster(hail);
                break;
            case ERUPTION:
                if (volcanoRemove(world, volcano) != 0)
                    throw new IllegalStateException("volcano remove: " + abiLastErrorCode());
                volcano = -1;
                break;
            default:
                break;
        }
    }

    static int removeDisaster(int id) {
        if (id < 0) return -1;
        if (disasterRemove(world, id) != 0)
            throw new IllegalStateException("disaster remove: " + abiLastErrorCode());
        return -1;
    }

    static void step() {
        if (disasterAdvance(world, DT) != 0)
            throw new IllegalStateException("advance: " + abiLastErrorCode());
        if (disasterApplyForces(world, 1.225, 1.0, 4.0, DT, 1,
                outBodies.address(), outImpacts.address()) != 0)
            throw new IllegalStateException("apply: " + abiLastErrorCode());

        if (volcanoAdvance(world, DT) != 0)
            throw new IllegalStateException("volcano advance: " + abiLastErrorCode());
        if (volcanoApply(world, DT, 1_200.0, 0.2, 0.8, 1,
                bombCount.address(), meltedOut.address(), 8, meltedOutCount.address()) != 0)
            throw new IllegalStateException("volcano apply: " + abiLastErrorCode());

        worldStep(world, DT);
        if (abiLastErrorCode() != 0)
            throw new IllegalStateException("step: " + abiLastErrorCode());

        long wind  = Integer.toUnsignedLong(outBodies.get(ValueLayout.JAVA_INT, 0));
        long hail  = Integer.toUnsignedLong(outImpacts.get(ValueLayout.JAVA_INT, 0));
        long bombs = Integer.toUnsignedLong(bombCount.get(ValueLayout.JAVA_INT, 0));
        long melt  = Integer.toUnsignedLong(meltedOutCount.get(ValueLayout.JAVA_INT, 0));
        phaseWind  += wind;   allWind  += wind;
        phaseHail  += hail;   allHail  += hail;
        phaseBombs += bombs;  allBombs += bombs;
        phaseMelted += melt;  allMelted += melt;
    }

    static int fracturedCount() {
        int n = 0;
        for (int mesh : huts) {
            boolean broken = fractureMeshBodyIsFractured(world, mesh);
            if (abiLastErrorCode() != 0)
                throw new IllegalStateException("mesh " + mesh + ": " + abiLastErrorCode());
            if (broken) n++;
        }
        return n;
    }

    static long grainCount() {
        return softGranularParticleCount(world, pile);
    }

    static void report(Arena arena) {
        int fractured = fracturedCount();
        long grains = grainCount();

        MemorySegment pose = arena.allocate(24);
        MemorySegment vel  = arena.allocate(24);
        MemorySegment temp = arena.allocate(8);

        rigidBodyGetTranslationOut(world, witness, pose.address());
        rigidBodyGetLinvelOut(world, witness, vel.address());
        double mass = rigidBodyGetMass(world, witness);
        int status = rigidBodyGetStatus(world, witness);
        int why = abiLastErrorCode();
        int thermal = volcanoBodyTemperature(world, witness, temp.address());

        System.out.printf("fractured %d/%d, grains %d, wind %d, hail %d, bombs %d, melted %d%n",
                fractured, huts.length, grains, allWind, allHail, allBombs, allMelted);
        System.out.printf("witness (%.2f, %.2f, %.2f) m, speed %.2f m/s, mass %.1f kg, status %d, err %d%n",
                pose.get(ValueLayout.JAVA_DOUBLE, 0),
                pose.get(ValueLayout.JAVA_DOUBLE, 8),
                pose.get(ValueLayout.JAVA_DOUBLE, 16),
                Math.hypot(Math.hypot(
                        vel.get(ValueLayout.JAVA_DOUBLE, 0),
                        vel.get(ValueLayout.JAVA_DOUBLE, 8)),
                        vel.get(ValueLayout.JAVA_DOUBLE, 16)),
                mass, status, why);
        if (thermal == 0)
            System.out.printf("witness temperature %.1f K%n",
                    temp.get(ValueLayout.JAVA_DOUBLE, 0));
    }
}"##;

const TL_ALL_C: &str = r##"/* ⟦timeline.c -- 整个时间线：场景、状态机、每帧两个模块、|timeline.c -- the whole timeline: set, state machine, two modules per frame,⟧
   ⟦清理以及一份只读报告。|cleanup and a read-only report.⟧
   ⟦构建：cc timeline.c -I crates/mps-core/include -L target/release -lmps -lm|Build: cc timeline.c -I crates/mps-core/include -L target/release -lmps -lm⟧ */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "rigid_body.h"

#define FPS 60
#define DT (1.0 / FPS)
#define END (81 * FPS)
#define CLEAR_END    (9 * FPS)
#define TYPHOON_END  (33 * FPS)
#define STORM_END    (57 * FPS)
#define ERUPTION_END (75 * FPS)
#define NO_SOURCE UINT32_MAX

enum Phase { CLEAR, TYPHOON, STORM, ERUPTION, CLEANUP, REPORT };

static const char *const PHASE_NAMES[] = {
    "CLEAR", "TYPHOON", "STORM", "ERUPTION", "CLEANUP", "REPORT",
};

struct Scene {
    struct WorldHandle *world;
    RigidBodyHandleRaw witness;
    uint32_t pile;
    uint32_t huts[3];
    uint32_t typhoon, tornado, hail, volcano;
    uint32_t out_id, out_bodies, out_impacts, bomb_count, melted_out_count;
    uint64_t melted_out[8];
    long phase_wind, phase_hail, phase_bombs, phase_melted;
    long all_wind, all_hail, all_bombs, all_melted;
};

static void die(const char *what) {
    fprintf(stderr, "%s: %s\n", what, last_error_message());
    exit(1);
}

static enum Phase phase_at(int frame) {
    if (frame < CLEAR_END)    return CLEAR;
    if (frame < TYPHOON_END)  return TYPHOON;
    if (frame < STORM_END)    return STORM;
    if (frame < ERUPTION_END) return ERUPTION;
    if (frame < END)          return CLEANUP;
    return REPORT;
}

static void build_scene(struct Scene *s) {
    RigidBodyHandleRaw ground =
        world_insert_rigid_body(s->world, rigid_body_builder_build(rigid_body_builder_create(1)));
    struct Obb slab = { { 0.0, -0.5, 0.0 }, { 100.0, 0.5, 100.0 }, { 0.0, 0.0, 0.0, 1.0 } };
    world_insert_collider_with_parent(
        s->world, collider_builder_build(collider_builder_create_obb(slab)), ground);

    s->pile = granular_create(s->world, (struct Vec3){ 0.0, -9.81, 0.0 },
                              0.25, 2.0e5, 40.0, 0.6, 0.2);
    if (s->pile == UINT32_MAX) die("pile");

    struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(0);
    rigid_body_builder_set_translation(builder, (struct Vec3){ 0.0, 1.0, 8.0 });
    s->witness = world_insert_rigid_body(s->world, rigid_body_builder_build(builder));
    struct ColliderBuilderHandle *sphere =
        collider_builder_create_sphere((struct Sphere){ { 0.0, 0.0, 0.0 }, 1.0 });
    collider_builder_set_density(sphere, 2700.0);
    world_insert_collider_with_parent(
        s->world, collider_builder_build(sphere), s->witness);

    struct FractureMaterial material = { 30e9, 0.2, 1.0e6, 100.0, 2700.0 };

    struct Vec3 seeds[8];
    for (int ix = 0; ix < 2; ix++)
        for (int iy = 0; iy < 2; iy++)
            for (int iz = 0; iz < 2; iz++) {
                int i = (ix * 2 + iy) * 2 + iz;
                seeds[i].x = -0.25 + ix * 0.5;
                seeds[i].y = -0.3 + iy * 0.6;
                seeds[i].z = -0.25 + iz * 0.5;
            }

    struct ShapeDesc shape = { 1 /* ⟦ShapeType_Cuboid|ShapeType_Cuboid⟧ */, 0.5, 0.6, 0.5, 0.0 };
    for (int i = 0; i < 3; i++) {
        s->huts[i] = fracture_mesh_body_create_with_voronoi(
            s->world, shape, (struct Vec3){ -3.0 + i * 3.0, 0.6, 0.0 },
            (struct Vec3){ -0.5, -0.6, -0.5 }, (struct Vec3){ 0.5, 0.6, 0.5 },
            seeds, 8, material, Bool_FALSE, 0.05);
        if (s->huts[i] == UINT32_MAX) die("hut");

        if (!fracture_mesh_body_link_granular_debris(
                s->world, s->huts[i], s->pile, 1.0, 50.0, 0.25)._0)
            die("debris link");
    }
}

static int fractured_count(const struct Scene *s) {
    int n = 0;
    for (int i = 0; i < 3; i++)
        if (fracture_mesh_body_is_fractured(s->world, s->huts[i])._0) n++;
    return n;
}

static void enter(struct Scene *s, enum Phase phase) {
    s->phase_wind = s->phase_hail = s->phase_bombs = s->phase_melted = 0;
    switch (phase) {
        case TYPHOON:
            if (disaster_add_typhoon(s->world, (struct Vec3){ 30000.0, 0.0, 0.0 },
                                     45.0, 30000.0, (struct Vec3){ -8.0, 0.0, -3.0 },
                                     1.0, 0.0, 0.0, 0.0, &s->out_id) != ERR_OK)
                die("typhoon");
            s->typhoon = s->out_id;
            if (!fracture_mesh_body_trigger(s->world, s->huts[0])._0) die("hut 0");
            break;

        case STORM:
            if (disaster_add_tornado(s->world, (struct Vec3){ -30.0, 0.0, 0.0 },
                                     80.0, 12.0, 600.0, (struct Vec3){ 3.0, 0.0, 0.0 },
                                     1.0, 0.35, &s->out_id) != ERR_OK)
                die("tornado");
            s->tornado = s->out_id;
            if (disaster_add_hail(s->world, (struct Vec3){ 0.0, 0.0, 0.0 },
                                  200.0, 400.0, 0.01, &s->out_id) != ERR_OK)
                die("hail");
            s->hail = s->out_id;
            if (!fracture_mesh_body_trigger(s->world, s->huts[1])._0) die("hut 1");
            break;

        case ERUPTION:
            if (volcano_add(s->world, (struct Vec3){ 0.0, 0.0, 0.0 },
                            500.0, 5000.0, 60.0, 0.0, 3.0, &s->out_id) != ERR_OK)
                die("volcano");
            s->volcano = s->out_id;
            if (!fracture_mesh_body_trigger(s->world, s->huts[2])._0) die("hut 2");
            break;

        default:
            break;
    }
}

static void remove_disaster(struct Scene *s, uint32_t *id) {
    if (*id == NO_SOURCE) return;
    if (disaster_remove(s->world, *id) != ERR_OK) die("disaster remove");
    *id = NO_SOURCE;
}

static void leave(struct Scene *s, enum Phase phase) {
    printf("phase %-8s wind=%ld hail=%ld bombs=%ld melted=%ld fractured=%d/3 grains=%u\n",
           PHASE_NAMES[phase], s->phase_wind, s->phase_hail, s->phase_bombs,
           s->phase_melted, fractured_count(s),
           granular_particle_count(s->world, s->pile));
    switch (phase) {
        case TYPHOON:
            remove_disaster(s, &s->typhoon);
            break;
        case STORM:
            remove_disaster(s, &s->tornado);
            remove_disaster(s, &s->hail);
            break;
        case ERUPTION:
            if (volcano_remove(s->world, s->volcano) != ERR_OK) die("volcano remove");
            s->volcano = NO_SOURCE;
            break;
        default:
            break;
    }
}

static void step(struct Scene *s) {
    if (disaster_advance(s->world, DT) != ERR_OK) die("advance");
    if (disaster_apply_forces(s->world, 1.225, 1.0, 4.0, DT, Bool_TRUE,
                              &s->out_bodies, &s->out_impacts) != ERR_OK)
        die("apply");

    if (volcano_advance(s->world, DT) != ERR_OK) die("volcano advance");
    if (volcano_apply(s->world, DT, 1200.0, 0.2, 0.8, Bool_TRUE,
                      &s->bomb_count, s->melted_out, 8, &s->melted_out_count) != ERR_OK)
        die("volcano apply");

    world_step(s->world, DT);
    if (last_error_code() != ERR_OK) die("step");

    long wind  = s->out_bodies;
    long hail  = s->out_impacts;
    long bombs = s->bomb_count;
    long melt  = s->melted_out_count;
    s->phase_wind += wind;    s->all_wind += wind;
    s->phase_hail += hail;    s->all_hail += hail;
    s->phase_bombs += bombs;  s->all_bombs += bombs;
    s->phase_melted += melt;  s->all_melted += melt;
}

static void report(const struct Scene *s) {
    struct Vec3 pose, vel;
    double temp = 0.0;

    rigid_body_get_translation_out(s->world, s->witness, &pose);
    rigid_body_get_linvel_out(s->world, s->witness, &vel);
    double mass = rigid_body_get_mass(s->world, s->witness);
    uint32_t status = rigid_body_get_status(s->world, s->witness);
    uint32_t why = last_error_code();
    uint8_t thermal = volcano_body_temperature(s->world, s->witness, &temp);

    printf("fractured %d/3, grains %u, wind %ld, hail %ld, bombs %ld, melted %ld\n",
           fractured_count(s), granular_particle_count(s->world, s->pile),
           s->all_wind, s->all_hail, s->all_bombs, s->all_melted);
    printf("witness (%.2f, %.2f, %.2f) m, speed %.2f m/s, mass %.1f kg, status %u, err %u\n",
           pose.x, pose.y, pose.z,
           sqrt(vel.x * vel.x + vel.y * vel.y + vel.z * vel.z), mass, status, why);
    if (thermal == ERR_OK)
        printf("witness temperature %.1f K\n", temp);
}

int main(void) {
    struct Scene s = { 0 };
    s.typhoon = s.tornado = s.hail = s.volcano = NO_SOURCE;
    s.world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    if (s.world == NULL) die("world_create");

    build_scene(&s);

    enum Phase phase = CLEAR;
    enter(&s, phase);
    for (int frame = 0; frame < END; frame++) {
        enum Phase next = phase_at(frame);
        if (next != phase) {
            leave(&s, phase);          /* ⟦在旧阶段结束时移除|remove at the old phase's end⟧ */
            enter(&s, next);           /* ⟦在新阶段开始时添加|add at the new phase's start⟧ */
            phase = next;
        }
        step(&s);
    }
    leave(&s, phase);                  /* ⟦清理阶段在 END 结束|the cleanup phase ends at END⟧ */

    report(&s);

    for (int i = 0; i < 3; i++)
        fracture_mesh_body_remove(s.world, s.huts[i]);   /* ⟦break 后是空操作|a no-op after a break⟧ */
    world_destroy(s.world);
    return 0;
}"##;

// Java 22 FFM: the same timeline, every rigid-body entry by its C symbol.
const TL_ALL_FFM: &str = r##"package org.polaris2023.mps;

import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

/** ⟦无绑定层的完整时间线：一个世界，五个阶段。|The complete timeline with no binding layer: one world, five phases.⟧ */
public final class TimelineFfm {
    static final int FPS = 60;
    static final double DT = 1.0 / FPS;
    static final int END = 81 * FPS;
    static final int CLEAR_END    = 9 * FPS;
    static final int TYPHOON_END  = 33 * FPS;
    static final int STORM_END    = 57 * FPS;
    static final int ERUPTION_END = 75 * FPS;

    enum Phase { CLEAR, TYPHOON, STORM, ERUPTION, CLEANUP, REPORT }

    static final Linker LINKER = Linker.nativeLinker();
    static final MemoryLayout VEC3 = MemoryLayout.structLayout(
            JAVA_DOUBLE.withName("x"), JAVA_DOUBLE.withName("y"), JAVA_DOUBLE.withName("z"));
    static final MemoryLayout QUAT = MemoryLayout.structLayout(
            JAVA_DOUBLE.withName("i"), JAVA_DOUBLE.withName("j"),
            JAVA_DOUBLE.withName("k"), JAVA_DOUBLE.withName("w"));
    static final MemoryLayout OBB = MemoryLayout.structLayout(
            VEC3.withName("center"), VEC3.withName("half_extents"), QUAT.withName("rotation"));
    static final MemoryLayout SPHERE = MemoryLayout.structLayout(
            VEC3.withName("center"), JAVA_DOUBLE.withName("radius"));
    static final MemoryLayout SHAPE = MemoryLayout.structLayout(
            JAVA_INT.withName("shape_type"), MemoryLayout.paddingLayout(4),
            JAVA_DOUBLE.withName("a"), JAVA_DOUBLE.withName("b"),
            JAVA_DOUBLE.withName("c"), JAVA_DOUBLE.withName("d"));
    static final MemoryLayout MATERIAL = MemoryLayout.structLayout(
            JAVA_DOUBLE.withName("youngs_modulus"), JAVA_DOUBLE.withName("poisson_ratio"),
            JAVA_DOUBLE.withName("fracture_toughness"), JAVA_DOUBLE.withName("surface_energy"),
            JAVA_DOUBLE.withName("density"));

    static final class Api {
        MethodHandle create, destroy, step, insertBody, insertChild, bodyBuilder, bodyBuild,
                bodyAt, obbBuilder, sphereBuilder, colliderBuild, colliderDensity, granularCreate,
                granularCount, voronoi, linkDebris, trigger, removeMesh, isFractured,
                addTyphoon, addTornado, addHail, advance, applyForces, removeDisaster,
                volcanoAdd, volcanoAdvance, volcanoApply, volcanoRemove, temperature,
                translation, linvel, mass, status, lastError;
    }

    static Api api;
    static MemorySegment world;
    static int pile;
    static long witness;
    static final int[] huts = new int[3];
    static int typhoon = -1, tornado = -1, hail = -1, volcano = -1;
    static MemorySegment outId, outBodies, outImpacts, bombCount, meltedOut, meltedOutCount;
    static long phaseWind, phaseHail, phaseBombs, phaseMelted;
    static long allWind, allHail, allBombs, allMelted;

    static MethodHandle fn(SymbolLookup lib, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(), fd);
    }

    static MemorySegment vec(Arena arena, double x, double y, double z) {
        MemorySegment v = arena.allocate(VEC3);
        v.set(JAVA_DOUBLE, 0, x);
        v.set(JAVA_DOUBLE, 8, y);
        v.set(JAVA_DOUBLE, 16, z);
        return v;
    }

    static void buildScene(Arena arena) throws Throwable {
        long ground = (long) api.insertBody.invokeExact(world,
                (MemorySegment) api.bodyBuild.invokeExact(
                        (MemorySegment) api.bodyBuilder.invokeExact(1)));

        MemorySegment groundObb = arena.allocate(OBB);
        groundObb.set(JAVA_DOUBLE, 0, 0.0);
        groundObb.set(JAVA_DOUBLE, 8, -0.5);
        groundObb.set(JAVA_DOUBLE, 16, 0.0);
        groundObb.set(JAVA_DOUBLE, 24, 100.0);
        groundObb.set(JAVA_DOUBLE, 32, 0.5);
        groundObb.set(JAVA_DOUBLE, 40, 100.0);
        groundObb.set(JAVA_DOUBLE, 48, 0.0);
        groundObb.set(JAVA_DOUBLE, 56, 0.0);
        groundObb.set(JAVA_DOUBLE, 64, 0.0);
        groundObb.set(JAVA_DOUBLE, 72, 1.0);
        api.insertChild.invokeExact(world,
                (MemorySegment) api.colliderBuild.invokeExact(
                        (MemorySegment) api.obbBuilder.invokeExact(groundObb)), ground);

        // ⟦每一块碎片共用一个 DEM 堆：重力 (0, -9.81, 0)，0.25 m 颗粒。|One DEM pile for every piece: gravity (0, -9.81, 0), 0.25 m grains.⟧
        int pileRaw = (int) api.granularCreate.invokeExact(world, vec(arena, 0.0, -9.81, 0.0),
                0.25, 2.0e5, 40.0, 0.6, 0.2);
        if (pileRaw == -1) throw new IllegalStateException("pile");
        pile = pileRaw;

        // ⟦见证物：一个 1 m 的石球，距喷口 8 m，位于烟柱内。|The witness: a 1 m stone sphere 8 m from the vent, inside the plume.⟧
        MemorySegment wb = (MemorySegment) api.bodyBuilder.invokeExact(0);   // ⟦动态|dynamic⟧
        api.bodyAt.invokeExact(wb, vec(arena, 0.0, 1.0, 8.0));
        witness = (long) api.insertBody.invokeExact(world,
                (MemorySegment) api.bodyBuild.invokeExact(wb));
        MemorySegment sphere = arena.allocate(SPHERE);
        sphere.set(JAVA_DOUBLE, 0, 0.0);
        sphere.set(JAVA_DOUBLE, 8, 0.0);
        sphere.set(JAVA_DOUBLE, 16, 0.0);
        sphere.set(JAVA_DOUBLE, 24, 1.0);
        MemorySegment sphereBuilder = (MemorySegment) api.sphereBuilder.invokeExact(sphere);
        api.colliderDensity.invokeExact(sphereBuilder, 2700.0);   // ⟦kg/m3|kg/m3⟧
        api.insertChild.invokeExact(world,
                (MemorySegment) api.colliderBuild.invokeExact(sphereBuilder), witness);

        // ⟦FractureMaterial 是五个 f64 槽位，按此顺序排列。|FractureMaterial is five f64 slots, in this order.⟧
        MemorySegment material = arena.allocate(MATERIAL);
        material.set(JAVA_DOUBLE, 0, 30e9);        // ⟦youngs_modulus (Pa)|youngs_modulus (Pa)⟧
        material.set(JAVA_DOUBLE, 8, 0.2);         // ⟦poisson_ratio|poisson_ratio⟧
        material.set(JAVA_DOUBLE, 16, 1.0e6);      // ⟦fracture_toughness|fracture_toughness⟧
        material.set(JAVA_DOUBLE, 24, 100.0);      // ⟦surface_energy|surface_energy⟧
        material.set(JAVA_DOUBLE, 32, 2700.0);     // ⟦density (kg/m3)|density (kg/m3)⟧

        // ⟦局部盒体内 2 x 2 x 2 晶格上的八个种子点。|Eight seeds on a 2 x 2 x 2 lattice inside the local box.⟧
        MemorySegment seeds = arena.allocate(8 * 24L);
        int s = 0;
        for (int ix = 0; ix < 2; ix++)
            for (int iy = 0; iy < 2; iy++)
                for (int iz = 0; iz < 2; iz++) {
                    seeds.set(JAVA_DOUBLE, s * 24L,      -0.25 + ix * 0.5);
                    seeds.set(JAVA_DOUBLE, s * 24L + 8,  -0.3 + iy * 0.6);
                    seeds.set(JAVA_DOUBLE, s * 24L + 16, -0.25 + iz * 0.5);
                    s++;
                }

        MemorySegment shape = arena.allocate(SHAPE);
        shape.set(JAVA_INT, 0, 1);                  // ⟦ShapeType_Cuboid|ShapeType_Cuboid⟧
        shape.set(JAVA_DOUBLE, 8, 0.5);             // ⟦半尺寸；d 未使用|half extents; d unused⟧
        shape.set(JAVA_DOUBLE, 16, 0.6);
        shape.set(JAVA_DOUBLE, 24, 0.5);

        for (int i = 0; i < huts.length; i++) {
            int raw = (int) api.voronoi.invokeExact(world, shape,
                    vec(arena, -3.0 + i * 3.0, 0.6, 0.0),
                    vec(arena, -0.5, -0.6, -0.5),
                    vec(arena, 0.5, 0.6, 0.5),
                    seeds, 8, material, (byte) 0, 0.05);
            if (raw == -1) throw new IllegalStateException("hut " + i);
            huts[i] = raw;

            // ⟦每一片的最大半尺寸都小于 1 m，因此它会成为一颗颗粒。|Every piece is below 1 m of largest half-extent, so it becomes a grain.⟧
            if ((byte) api.linkDebris.invokeExact(world, huts[i], pile, 1.0, 50.0, 0.25) == 0)
                throw new IllegalStateException("debris link " + i);
        }
    }

    static void enter(Phase phase, Arena arena) throws Throwable {
        phaseWind = phaseHail = phaseBombs = phaseMelted = 0;
        switch (phase) {
            case TYPHOON:
                if ((byte) api.addTyphoon.invokeExact(world, vec(arena, 30000.0, 0.0, 0.0),
                        45.0, 30000.0, vec(arena, -8.0, 0.0, -3.0), 1.0, 0.0, 0.0, 0.0,
                        outId) != 0)
                    throw new IllegalStateException("typhoon");
                typhoon = outId.get(JAVA_INT, 0);
                if ((byte) api.trigger.invokeExact(world, huts[0]) == 0)
                    throw new IllegalStateException("hut 0");
                break;

            case STORM:
                if ((byte) api.addTornado.invokeExact(world, vec(arena, -30.0, 0.0, 0.0),
                        80.0, 12.0, 600.0, vec(arena, 3.0, 0.0, 0.0), 1.0, 0.35,
                        outId) != 0)
                    throw new IllegalStateException("tornado");
                tornado = outId.get(JAVA_INT, 0);
                if ((byte) api.addHail.invokeExact(world, vec(arena, 0.0, 0.0, 0.0),
                        200.0, 400.0, 0.01, outId) != 0)
                    throw new IllegalStateException("hail");
                hail = outId.get(JAVA_INT, 0);
                if ((byte) api.trigger.invokeExact(world, huts[1]) == 0)
                    throw new IllegalStateException("hut 1");
                break;

            case ERUPTION:
                if ((byte) api.volcanoAdd.invokeExact(world, vec(arena, 0.0, 0.0, 0.0),
                        500.0, 5000.0, 60.0, 0.0, 3.0, outId) != 0)
                    throw new IllegalStateException("volcano");
                volcano = outId.get(JAVA_INT, 0);
                if ((byte) api.trigger.invokeExact(world, huts[2]) == 0)
                    throw new IllegalStateException("hut 2");
                break;

            default:
                break;
        }
    }

    static int removeDisaster(int id) throws Throwable {
        if (id < 0) return -1;
        if ((byte) api.removeDisaster.invokeExact(world, id) != 0)
            throw new IllegalStateException("disaster remove");
        return -1;
    }

    static void leave(Phase phase) throws Throwable {
        System.out.printf("phase %-8s wind=%d hail=%d bombs=%d melted=%d fractured=%d/%d grains=%d%n",
                phase, phaseWind, phaseHail, phaseBombs, phaseMelted,
                fracturedCount(), huts.length, grainCount());
        switch (phase) {
            case TYPHOON:
                typhoon = removeDisaster(typhoon);
                break;
            case STORM:
                tornado = removeDisaster(tornado);
                hail    = removeDisaster(hail);
                break;
            case ERUPTION:
                if ((byte) api.volcanoRemove.invokeExact(world, volcano) != 0)
                    throw new IllegalStateException("volcano remove");
                volcano = -1;
                break;
            default:
                break;
        }
    }

    static void step() throws Throwable {
        if ((byte) api.advance.invokeExact(world, DT) != 0)
            throw new IllegalStateException("advance");
        if ((byte) api.applyForces.invokeExact(world, 1.225, 1.0, 4.0, DT,
                (byte) 1, outBodies, outImpacts) != 0)
            throw new IllegalStateException("apply");

        if ((byte) api.volcanoAdvance.invokeExact(world, DT) != 0)
            throw new IllegalStateException("volcano advance");
        if ((byte) api.volcanoApply.invokeExact(world, DT, 1200.0, 0.2, 0.8, (byte) 1,
                bombCount, meltedOut, 8, meltedOutCount) != 0)
            throw new IllegalStateException("volcano apply");

        api.step.invokeExact(world, DT);
        if ((int) api.lastError.invokeExact() != 0)
            throw new IllegalStateException("step");

        // ⟦步进后读取计数器：状态和计数描述同一帧。|Read the counters after the step: state and counts describe the same frame.⟧
        long wind  = Integer.toUnsignedLong(outBodies.get(JAVA_INT, 0));
        long hailN = Integer.toUnsignedLong(outImpacts.get(JAVA_INT, 0));
        long bombs = Integer.toUnsignedLong(bombCount.get(JAVA_INT, 0));
        long melt  = Integer.toUnsignedLong(meltedOutCount.get(JAVA_INT, 0));
        phaseWind  += wind;   allWind  += wind;
        phaseHail  += hailN;  allHail  += hailN;
        phaseBombs += bombs;  allBombs += bombs;
        phaseMelted += melt;  allMelted += melt;
    }

    static int fracturedCount() throws Throwable {
        int n = 0;
        for (int mesh : huts) {
            boolean broken = (byte) api.isFractured.invokeExact(world, mesh) != 0;
            if ((int) api.lastError.invokeExact() != 0)   // ⟦过期 ID 也会回答 false|false also answers for a stale id⟧
                throw new IllegalStateException("mesh " + mesh);
            if (broken) n++;
        }
        return n;
    }

    static long grainCount() throws Throwable {
        return Integer.toUnsignedLong((int) api.granularCount.invokeExact(world, pile));
    }

    static void report(Arena arena) throws Throwable {
        int fractured = fracturedCount();
        long grains = grainCount();

        MemorySegment pose = arena.allocate(24);
        MemorySegment vel  = arena.allocate(24);
        MemorySegment temp = arena.allocate(8);

        api.translation.invokeExact(world, witness, pose);
        api.linvel.invokeExact(world, witness, vel);
        double mass = (double) api.mass.invokeExact(world, witness);
        int status = (int) api.status.invokeExact(world, witness);   // ⟦0 = 动态|0 = dynamic⟧
        int why = (int) api.lastError.invokeExact();
        int thermal = (byte) api.temperature.invokeExact(world, witness, temp);

        System.out.printf("fractured %d/%d, grains %d, wind %d, hail %d, bombs %d, melted %d%n",
                fractured, huts.length, grains, allWind, allHail, allBombs, allMelted);
        System.out.printf("witness (%.2f, %.2f, %.2f) m, speed %.2f m/s, mass %.1f kg, status %d, err %d%n",
                pose.get(JAVA_DOUBLE, 0),
                pose.get(JAVA_DOUBLE, 8),
                pose.get(JAVA_DOUBLE, 16),
                Math.hypot(Math.hypot(
                        vel.get(JAVA_DOUBLE, 0),
                        vel.get(JAVA_DOUBLE, 8)),
                        vel.get(JAVA_DOUBLE, 16)),
                mass, status, why);
        if (thermal == 0)
            System.out.printf("witness temperature %.1f K%n", temp.get(JAVA_DOUBLE, 0));
    }

    public static void main(String[] args) throws Throwable {
        try (Arena arena = Arena.ofConfined()) {
            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(args[0]), arena);

            MethodHandle supports = fn(lib, "abi_supports_ffm", FunctionDescriptor.of(JAVA_BYTE));
            if ((byte) supports.invokeExact() != 1)
                throw new IllegalStateException("cdylib reports no FFM surface");

            Api a = new Api();
            a.create = fn(lib, "world_create", FunctionDescriptor.of(ADDRESS, VEC3));
            a.destroy = fn(lib, "world_destroy", FunctionDescriptor.ofVoid(ADDRESS));
            a.step = fn(lib, "world_step", FunctionDescriptor.ofVoid(ADDRESS, JAVA_DOUBLE));
            a.insertBody = fn(lib, "world_insert_rigid_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            a.insertChild = fn(lib, "world_insert_collider_with_parent",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS, JAVA_LONG));
            a.bodyBuilder = fn(lib, "rigid_body_builder_create",
                    FunctionDescriptor.of(ADDRESS, JAVA_INT));
            a.bodyBuild = fn(lib, "rigid_body_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            a.bodyAt = fn(lib, "rigid_body_builder_set_translation",
                    FunctionDescriptor.ofVoid(ADDRESS, VEC3));
            a.obbBuilder = fn(lib, "collider_builder_create_obb",
                    FunctionDescriptor.of(ADDRESS, OBB));
            a.sphereBuilder = fn(lib, "collider_builder_create_sphere",
                    FunctionDescriptor.of(ADDRESS, SPHERE));
            a.colliderBuild = fn(lib, "collider_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            a.colliderDensity = fn(lib, "collider_builder_set_density",
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_DOUBLE));
            a.granularCreate = fn(lib, "granular_create",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, VEC3, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE));
            a.granularCount = fn(lib, "granular_particle_count",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT));
            a.voronoi = fn(lib, "fracture_mesh_body_create_with_voronoi",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, SHAPE, VEC3, VEC3, VEC3,
                            ADDRESS, JAVA_INT, MATERIAL, JAVA_BYTE, JAVA_DOUBLE));
            a.linkDebris = fn(lib, "fracture_mesh_body_link_granular_debris",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT, JAVA_INT,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE));
            a.trigger = fn(lib, "fracture_mesh_body_trigger",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT));
            a.removeMesh = fn(lib, "fracture_mesh_body_remove",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT));
            a.isFractured = fn(lib, "fracture_mesh_body_is_fractured",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT));
            a.addTyphoon = fn(lib, "disaster_add_typhoon",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, VEC3, JAVA_DOUBLE, JAVA_DOUBLE,
                            VEC3, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, ADDRESS));
            a.addTornado = fn(lib, "disaster_add_tornado",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, VEC3, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, VEC3, JAVA_DOUBLE, JAVA_DOUBLE, ADDRESS));
            a.addHail = fn(lib, "disaster_add_hail",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, VEC3, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, ADDRESS));
            a.advance = fn(lib, "disaster_advance",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_DOUBLE));
            a.applyForces = fn(lib, "disaster_apply_forces",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_BYTE, ADDRESS, ADDRESS));
            a.removeDisaster = fn(lib, "disaster_remove",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT));
            a.volcanoAdd = fn(lib, "volcano_add",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, VEC3, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, ADDRESS));
            a.volcanoAdvance = fn(lib, "volcano_advance",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_DOUBLE));
            a.volcanoApply = fn(lib, "volcano_apply",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_BYTE, ADDRESS, ADDRESS,
                            JAVA_INT, ADDRESS));
            a.volcanoRemove = fn(lib, "volcano_remove",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT));
            a.temperature = fn(lib, "volcano_body_temperature",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_LONG, ADDRESS));
            a.translation = fn(lib, "rigid_body_get_translation_out",
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_LONG, ADDRESS));
            a.linvel = fn(lib, "rigid_body_get_linvel_out",
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_LONG, ADDRESS));
            a.mass = fn(lib, "rigid_body_get_mass",
                    FunctionDescriptor.of(JAVA_DOUBLE, ADDRESS, JAVA_LONG));
            a.status = fn(lib, "rigid_body_get_status",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG));
            a.lastError = fn(lib, "last_error_code", FunctionDescriptor.of(JAVA_INT));
            api = a;

            world = (MemorySegment) a.create.invokeExact(vec(arena, 0.0, -9.81, 0.0));
            if (world.address() == 0) throw new IllegalStateException("worldCreate");

            outId          = arena.allocate(4);
            outBodies      = arena.allocate(4);
            outImpacts     = arena.allocate(4);
            bombCount      = arena.allocate(4);
            meltedOut      = arena.allocate(8 * 8L);   // ⟦最多 8 个原始句柄|up to 8 raw handles⟧
            meltedOutCount = arena.allocate(4);

            buildScene(arena);

            Phase phase = Phase.CLEAR;
            enter(phase, arena);
            for (int frame = 0; frame < END; frame++) {
                Phase next = phaseAt(frame);
                if (next != phase) {
                    leave(phase);       // ⟦在旧阶段结束时移除|remove at the old phase's end⟧
                    enter(next, arena); // ⟦在新阶段开始时添加|add at the new phase's start⟧
                    phase = next;
                }
                step();
            }
            leave(phase);               // ⟦清理阶段在 END 结束|the cleanup phase ends at END⟧

            report(arena);

            for (int mesh : huts)
                a.removeMesh.invokeExact(world, mesh);   // ⟦break 后是空操作|a no-op after a break⟧
            a.destroy.invokeExact(world);
        }
    }

    static Phase phaseAt(int frame) {
        if (frame < CLEAR_END)    return Phase.CLEAR;
        if (frame < TYPHOON_END)  return Phase.TYPHOON;
        if (frame < STORM_END)    return Phase.STORM;
        if (frame < ERUPTION_END) return Phase.ERUPTION;
        if (frame < END)          return Phase.CLEANUP;
        return Phase.REPORT;
    }
}"##;

const TL_ALL_RUST: &str = r##"// ⟦timeline.rs -- 公共 C ABI 上的整个时间线：`#[repr(C)]` 镜像|timeline.rs -- the whole timeline on the public C ABI: `#[repr(C)]` mirrors⟧
// ⟦头文件值类型，以及其|of the header's value types and `unsafe extern "C"` declarations of its⟧
// ⟦导出符号的 `unsafe extern "C"` 声明。阶段表是唯一的状态；世界保存其余内容。|exports. The phase table is the only state; the world holds the rest.⟧
use std::ffi::{c_char, c_void, CStr};

const FPS: i32 = 60;
const DT: f64 = 1.0 / FPS as f64;
const END: i32 = 81 * FPS;
const CLEAR_END: i32 = 9 * FPS;
const TYPHOON_END: i32 = 33 * FPS;
const STORM_END: i32 = 57 * FPS;
const ERUPTION_END: i32 = 75 * FPS;

/// ⟦struct Vec3 { double x, y, z; }|struct Vec3 { double x, y, z; }⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct Vec3 { x: f64, y: f64, z: f64 }

/// ⟦struct Quat { double i, j, k, w; }|struct Quat { double i, j, k, w; }⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct Quat { i: f64, j: f64, k: f64, w: f64 }

/// ⟦struct Sphere { Vec3 center; double radius; }|struct Sphere { Vec3 center; double radius; }⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct Sphere { center: Vec3, radius: f64 }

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
    fn collider_builder_create_sphere(sphere: Sphere) -> *mut c_void;
    fn collider_builder_set_density(builder: *mut c_void, density: f64);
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
    fn fracture_mesh_body_trigger(world: *mut c_void, id: u32) -> Bool;
    fn fracture_mesh_body_link_granular_debris(
        world: *mut c_void,
        id: u32,
        granular_id: u32,
        size_threshold: f64,
        grain_mass: f64,
        grain_radius: f64,
    ) -> Bool;
    fn fracture_mesh_body_is_fractured(world: *mut c_void, id: u32) -> Bool;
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

    fn volcano_add(
        world: *mut c_void,
        vent: Vec3,
        plume_radius: f64,
        plume_height: f64,
        max_updraft: f64,
        lava_temperature: f64,
        ejecta_rate: f64,
        out_id: *mut u32,
    ) -> u8;
    fn volcano_advance(world: *mut c_void, dt: f64) -> u8;
    fn volcano_apply(
        world: *mut c_void,
        dt: f64,
        melt_point: f64,
        melt_rate: f64,
        heat_exchange_rate: f64,
        wake_up: Bool,
        out_bomb_count: *mut u32,
        out_melted: *mut u64,
        melted_capacity: u32,
        out_melted_count: *mut u32,
    ) -> u8;
    fn volcano_remove(world: *mut c_void, id: u32) -> u8;
    fn volcano_body_temperature(world: *mut c_void, body: u64, out_temp: *mut f64) -> u8;

    fn rigid_body_get_translation_out(world: *const c_void, body: u64, out: *mut Vec3);
    fn rigid_body_get_linvel_out(world: *const c_void, body: u64, out: *mut Vec3);
    fn rigid_body_get_mass(world: *mut c_void, body: u64) -> f64;
    fn rigid_body_get_status(world: *const c_void, body: u64) -> u32;
    fn last_error_code() -> u32;
    fn last_error_message() -> *const c_char;
}

/// ⟦C ABI 通过线程局部错误槽报告失败，从不 panic。|The C ABI reports failure through the thread-local error slot, never a panic.⟧
fn fail(context: &str) -> ! {
    let code = unsafe { last_error_code() };
    let message = unsafe { CStr::from_ptr(last_error_message()) };
    panic!("{context}: {} (code {code})", message.to_string_lossy());
}

#[derive(Clone, Copy, PartialEq)]
enum Phase { Clear, Typhoon, Storm, Eruption, Cleanup, Report }

impl Phase {
    fn name(self) -> &'static str {
        match self {
            Phase::Clear => "CLEAR",
            Phase::Typhoon => "TYPHOON",
            Phase::Storm => "STORM",
            Phase::Eruption => "ERUPTION",
            Phase::Cleanup => "CLEANUP",
            Phase::Report => "REPORT",
        }
    }
}

fn phase_at(frame: i32) -> Phase {
    if frame < CLEAR_END {
        Phase::Clear
    } else if frame < TYPHOON_END {
        Phase::Typhoon
    } else if frame < STORM_END {
        Phase::Storm
    } else if frame < ERUPTION_END {
        Phase::Eruption
    } else if frame < END {
        Phase::Cleanup
    } else {
        Phase::Report
    }
}

struct Scene {
    world: *mut c_void,
    witness: u64,
    pile: u32,
    huts: [u32; 3],
    typhoon: Option<u32>,
    tornado: Option<u32>,
    hail: Option<u32>,
    volcano: Option<u32>,
    out_id: u32,
    out_bodies: u32,
    out_impacts: u32,
    bomb_count: u32,
    melted_out_count: u32,
    melted_out: [u64; 8],
    phase_wind: u64,
    phase_hail: u64,
    phase_bombs: u64,
    phase_melted: u64,
    all_wind: u64,
    all_hail: u64,
    all_bombs: u64,
    all_melted: u64,
}

fn build_scene(s: &mut Scene) {
    unsafe {
        let ground = world_insert_rigid_body(
            s.world,
            rigid_body_builder_build(rigid_body_builder_create(1)), // ⟦BodyStatus_Fixed|BodyStatus_Fixed⟧
        );
        let slab = Obb {
            center: Vec3 { x: 0.0, y: -0.5, z: 0.0 },
            half_extents: Vec3 { x: 100.0, y: 0.5, z: 100.0 },
            rotation: Quat { i: 0.0, j: 0.0, k: 0.0, w: 1.0 },
        };
        world_insert_collider_with_parent(
            s.world,
            collider_builder_build(collider_builder_create_obb(slab)),
            ground,
        );

        s.pile = granular_create(
            s.world,
            Vec3 { x: 0.0, y: -9.81, z: 0.0 },
            0.25,
            2.0e5,
            40.0,
            0.6,
            0.2,
        );
        if s.pile == u32::MAX {
            fail("pile");
        }

        let builder = rigid_body_builder_create(0); // ⟦BodyStatus_Dynamic|BodyStatus_Dynamic⟧
        rigid_body_builder_set_translation(builder, Vec3 { x: 0.0, y: 1.0, z: 8.0 });
        s.witness = world_insert_rigid_body(s.world, rigid_body_builder_build(builder));
        let sphere = collider_builder_create_sphere(Sphere {
            center: Vec3 { x: 0.0, y: 0.0, z: 0.0 },
            radius: 1.0,
        });
        collider_builder_set_density(sphere, 2700.0);
        world_insert_collider_with_parent(
            s.world,
            collider_builder_build(sphere),
            s.witness,
        );

        let material = FractureMaterial {
            youngs_modulus: 30e9,
            poisson_ratio: 0.2,
            fracture_toughness: 1.0e6,
            surface_energy: 100.0,
            density: 2700.0,
        };

        let mut seeds = [Vec3 { x: 0.0, y: 0.0, z: 0.0 }; 8];
        for ix in 0..2 {
            for iy in 0..2 {
                for iz in 0..2 {
                    seeds[(ix * 2 + iy) * 2 + iz] = Vec3 {
                        x: -0.25 + ix as f64 * 0.5,
                        y: -0.3 + iy as f64 * 0.6,
                        z: -0.25 + iz as f64 * 0.5,
                    };
                }
            }
        }

        let shape = ShapeDesc { shape_type: 1 /* ⟦Cuboid|Cuboid⟧ */, a: 0.5, b: 0.6, c: 0.5, d: 0.0 };
        for i in 0..3 {
            s.huts[i] = fracture_mesh_body_create_with_voronoi(
                s.world,
                shape,
                Vec3 { x: -3.0 + i as f64 * 3.0, y: 0.6, z: 0.0 },
                Vec3 { x: -0.5, y: -0.6, z: -0.5 },
                Vec3 { x: 0.5, y: 0.6, z: 0.5 },
                seeds.as_ptr(),
                8,
                material,
                BOOL_FALSE, // ⟦connect_fragments|connect_fragments⟧
                0.05,       // ⟦edge_shrink|edge_shrink⟧
            );
            if s.huts[i] == u32::MAX {
                fail("hut");
            }

            if fracture_mesh_body_link_granular_debris(
                s.world, s.huts[i], s.pile, 1.0, 50.0, 0.25,
            )._0 == 0
            {
                fail("debris link");
            }
        }
    }
}

fn fractured_count(s: &Scene) -> usize {
    let mut n = 0;
    for hut in s.huts {
        if unsafe { fracture_mesh_body_is_fractured(s.world, hut)._0 != 0 } {
            n += 1;
        }
    }
    n
}

fn grain_count(s: &Scene) -> u32 {
    unsafe { granular_particle_count(s.world, s.pile) }
}

fn enter(s: &mut Scene, phase: Phase) {
    s.phase_wind = 0;
    s.phase_hail = 0;
    s.phase_bombs = 0;
    s.phase_melted = 0;

    match phase {
        Phase::Typhoon => unsafe {
            if disaster_add_typhoon(
                s.world,
                Vec3 { x: 30_000.0, y: 0.0, z: 0.0 },
                45.0,
                30_000.0,
                Vec3 { x: -8.0, y: 0.0, z: -3.0 },
                1.0,
                0.0,
                0.0,
                0.0,
                &mut s.out_id,
            ) != 0
            {
                fail("typhoon");
            }
            s.typhoon = Some(s.out_id);
            if fracture_mesh_body_trigger(s.world, s.huts[0])._0 == 0 {
                fail("hut 0");
            }
        },
        Phase::Storm => unsafe {
            if disaster_add_tornado(
                s.world,
                Vec3 { x: -30.0, y: 0.0, z: 0.0 },
                80.0,
                12.0,
                600.0,
                Vec3 { x: 3.0, y: 0.0, z: 0.0 },
                1.0,
                0.35,
                &mut s.out_id,
            ) != 0
            {
                fail("tornado");
            }
            s.tornado = Some(s.out_id);
            if disaster_add_hail(
                s.world,
                Vec3 { x: 0.0, y: 0.0, z: 0.0 },
                200.0,
                400.0,
                0.01,
                &mut s.out_id,
            ) != 0
            {
                fail("hail");
            }
            s.hail = Some(s.out_id);
            if fracture_mesh_body_trigger(s.world, s.huts[1])._0 == 0 {
                fail("hut 1");
            }
        },
        Phase::Eruption => unsafe {
            if volcano_add(
                s.world,
                Vec3 { x: 0.0, y: 0.0, z: 0.0 },
                500.0,
                5_000.0,
                60.0,
                0.0,
                3.0,
                &mut s.out_id,
            ) != 0
            {
                fail("volcano");
            }
            s.volcano = Some(s.out_id);
            if fracture_mesh_body_trigger(s.world, s.huts[2])._0 == 0 {
                fail("hut 2");
            }
        },
        Phase::Clear | Phase::Cleanup | Phase::Report => {}
    }
}

fn remove_disaster(world: *mut c_void, id: &mut Option<u32>) {
    let Some(source) = *id else { return };
    unsafe {
        if disaster_remove(world, source) != 0 {
            fail("disaster remove");
        }
    }
    *id = None;
}

fn leave(s: &mut Scene, phase: Phase) {
    println!(
        "phase {:<8} wind={} hail={} bombs={} melted={} fractured={}/3 grains={}",
        phase.name(),
        s.phase_wind,
        s.phase_hail,
        s.phase_bombs,
        s.phase_melted,
        fractured_count(s),
        grain_count(s)
    );
    match phase {
        Phase::Typhoon => remove_disaster(s.world, &mut s.typhoon),
        Phase::Storm => {
            remove_disaster(s.world, &mut s.tornado);
            remove_disaster(s.world, &mut s.hail);
        }
        Phase::Eruption => {
            if let Some(id) = s.volcano {
                unsafe {
                    if volcano_remove(s.world, id) != 0 {
                        fail("volcano remove");
                    }
                }
                s.volcano = None;
            }
        }
        Phase::Clear | Phase::Cleanup | Phase::Report => {}
    }
}

fn step(s: &mut Scene) {
    unsafe {
        if disaster_advance(s.world, DT) != 0 {
            fail("advance");
        }
        if disaster_apply_forces(
            s.world,
            1.225,
            1.0,
            4.0,
            DT,
            BOOL_TRUE,
            &mut s.out_bodies,
            &mut s.out_impacts,
        ) != 0
        {
            fail("apply");
        }

        if volcano_advance(s.world, DT) != 0 {
            fail("volcano advance");
        }
        if volcano_apply(
            s.world,
            DT,
            1_200.0,
            0.2,
            0.8,
            BOOL_TRUE,
            &mut s.bomb_count,
            s.melted_out.as_mut_ptr(),
            8,
            &mut s.melted_out_count,
        ) != 0
        {
            fail("volcano apply");
        }

        world_step(s.world, DT);
        if last_error_code() != 0 {
            fail("step");
        }

        let wind = u64::from(s.out_bodies);
        let hail = u64::from(s.out_impacts);
        let bombs = u64::from(s.bomb_count);
        let melt = u64::from(s.melted_out_count);
        s.phase_wind += wind;
        s.all_wind += wind;
        s.phase_hail += hail;
        s.all_hail += hail;
        s.phase_bombs += bombs;
        s.all_bombs += bombs;
        s.phase_melted += melt;
        s.all_melted += melt;
    }
}

fn report(s: &Scene) {
    unsafe {
        let mut pose = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
        let mut vel = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
        let mut temp = 0.0f64;

        rigid_body_get_translation_out(s.world, s.witness, &mut pose);
        rigid_body_get_linvel_out(s.world, s.witness, &mut vel);
        let mass = rigid_body_get_mass(s.world, s.witness);
        let status = rigid_body_get_status(s.world, s.witness);
        let why = last_error_code();
        let thermal = volcano_body_temperature(s.world, s.witness, &mut temp);

        println!(
            "fractured {}/3, grains {}, wind {}, hail {}, bombs {}, melted {}",
            fractured_count(s),
            grain_count(s),
            s.all_wind,
            s.all_hail,
            s.all_bombs,
            s.all_melted
        );
        println!(
            "witness ({:.2}, {:.2}, {:.2}) m, speed {:.2} m/s, mass {:.1} kg, \
             status {status}, err {why}",
            pose.x,
            pose.y,
            pose.z,
            vel.x.hypot(vel.y).hypot(vel.z),
            mass
        );
        if thermal == 0 {
            println!("witness temperature {temp:.1} K");
        }
    }
}

fn main() {
    unsafe {
        let world = world_create(Vec3 { x: 0.0, y: -9.81, z: 0.0 });
        if world.is_null() {
            fail("world_create");
        }

        let mut scene = Scene {
            world,
            witness: 0,
            pile: 0,
            huts: [0; 3],
            typhoon: None,
            tornado: None,
            hail: None,
            volcano: None,
            out_id: 0,
            out_bodies: 0,
            out_impacts: 0,
            bomb_count: 0,
            melted_out_count: 0,
            melted_out: [0; 8],
            phase_wind: 0,
            phase_hail: 0,
            phase_bombs: 0,
            phase_melted: 0,
            all_wind: 0,
            all_hail: 0,
            all_bombs: 0,
            all_melted: 0,
        };

        build_scene(&mut scene);

        let mut phase = Phase::Clear;
        enter(&mut scene, phase);
        for frame in 0..END {
            let next = phase_at(frame);
            if next != phase {
                leave(&mut scene, phase); // ⟦在旧阶段结束时移除|remove at the old phase's end⟧
                enter(&mut scene, next); // ⟦在新阶段开始时添加|add at the new phase's start⟧
                phase = next;
            }
            step(&mut scene);
        }
        leave(&mut scene, phase); // ⟦清理阶段在 END 结束|the cleanup phase ends at END⟧

        report(&scene);

        for hut in scene.huts {
            fracture_mesh_body_remove(world, hut); // ⟦break 后是空操作|a no-op after a break⟧
        }
        world_destroy(world);
    }
}"##;

/// Timeline tutorial — a state machine that drives one world through clear
/// weather, a typhoon, a tornado with hail, an eruption, cleanup and a
/// read-only damage report.
///
/// The prose is in `i18n/locales/*.ftl` (`tl-*`); the code lives in the
/// constants above so a snippet can never be mangled by the i18n pipeline.
pub fn TimelineTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-timeline", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("tl-tag") } }
                h1 { class: "page-title", { t!("tl-title") } }
                p { class: "page-desc", { t!("tl-desc") } }
            }
            div { class: "page-index", "T·40" }
        }

        // ── Opening ─────────────────────────────────────────────────────
        div { class: "section-card",
            p { class: "p-lead", { t!("tl-intro") } }
        }

        // ── 1. The timeline as a table ──────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("tl-s1-title") } }
            p { class: "p-lead", { t!("tl-s1-p1") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("tl-s1-h1") } }
                        th { { t!("tl-s1-h2") } }
                        th { { t!("tl-s1-h3") } }
                        th { { t!("tl-s1-h4") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("tl-s1-r1c1") } }
                            td { { t!("tl-s1-r1c2") } }
                            td { { t!("tl-s1-r1c3") } }
                            td { { t!("tl-s1-r1c4") } }
                        }
                        tr {
                            td { { t!("tl-s1-r2c1") } }
                            td { { t!("tl-s1-r2c2") } }
                            td { { t!("tl-s1-r2c3") } }
                            td { { t!("tl-s1-r2c4") } }
                        }
                        tr {
                            td { { t!("tl-s1-r3c1") } }
                            td { { t!("tl-s1-r3c2") } }
                            td { { t!("tl-s1-r3c3") } }
                            td { { t!("tl-s1-r3c4") } }
                        }
                        tr {
                            td { { t!("tl-s1-r4c1") } }
                            td { { t!("tl-s1-r4c2") } }
                            td { { t!("tl-s1-r4c3") } }
                            td { { t!("tl-s1-r4c4") } }
                        }
                        tr {
                            td { { t!("tl-s1-r5c1") } }
                            td { { t!("tl-s1-r5c2") } }
                            td { { t!("tl-s1-r5c3") } }
                            td { { t!("tl-s1-r5c4") } }
                        }
                        tr {
                            td { { t!("tl-s1-r6c1") } }
                            td { { t!("tl-s1-r6c2") } }
                            td { { t!("tl-s1-r6c3") } }
                            td { { t!("tl-s1-r6c4") } }
                        }
                    }
                }
            }
            p { class: "p-muted", { t!("tl-s1-p2") } }
        }

        // ── 2. Add at the phase start, remove at the phase end ─────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("tl-s2-title") } }
            p { class: "p-lead", { t!("tl-s2-p1") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(TL_CLOCK) } } }
            }
            p { class: "p-muted", { t!("tl-s2-p2") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(TL_SOURCES) } } }
            }
            div { class: "callout-note",
                p { { t!("tl-s2-note") } }
            }
            p { class: "p-muted", { t!("tl-s2-p3") } }
        }

        // ── 3. The wreckage ─────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("tl-s3-title") } }
            p { class: "p-lead", { t!("tl-s3-p1") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(TL_WRECK) } } }
            }
            p { class: "p-muted", { t!("tl-s3-p2") } }
            p { class: "p-muted", { t!("tl-s3-p3") } }
        }

        // ── 4. Counters per frame, totals per phase ─────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("tl-s4-title") } }
            p { class: "p-lead", { t!("tl-s4-p1") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(TL_STEP) } } }
            }
            p { class: "p-muted", { t!("tl-s4-p2") } }
            p { class: "p-muted", { t!("tl-s4-p3") } }
        }

        // ── 5. The read-only report ─────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("tl-s5-title") } }
            p { class: "p-lead", { t!("tl-s5-p1") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(TL_REPORT) } } }
            }
            p { class: "p-muted", { t!("tl-s5-p2") } }
            p { class: "p-muted", { t!("tl-s5-p3") } }
        }

        // ── 6. The complete program ─────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("tl-s6-title") } }
            p { class: "p-lead", { t!("tl-s6-p1") } }
            div { class: "code-lang-group",
                // Four frames: the C ABI is the reference, the JNI and FFM hosts
                // reach the same exports, and the Rust host links them directly.
                pre { "data-lang": "c", code { { crate::code_loc::loc(TL_ALL_C) } } }
                pre { "data-lang": "jni", code { { crate::code_loc::loc(TL_ALL) } } }
                pre { "data-lang": "ffm", code { { crate::code_loc::loc(TL_ALL_FFM) } } }
                pre { "data-lang": "rust", code { { crate::code_loc::loc(TL_ALL_RUST) } } }
            }
            p { class: "p-muted", { t!("tl-s6-p2") } }
        }

        }
    }
}
