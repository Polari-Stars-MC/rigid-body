package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;

import static java.lang.foreign.ValueLayout.JAVA_DOUBLE;

/**
 * JNI smoke fixture — 参考系图与帧作用域（ADR-0049 / ADR-0050）。
 *
 * 与同目录其它 fixture 一样是独立冒烟：{@code System.load} 加载 mps 库后依次
 * 断言 cosmos 的帧 API。要点：
 *
 * <ul>
 *   <li>帧 id 从 <b>1</b> 起（0 是失败哨兵，与 packed body handle 同一处理）；</li>
 *   <li>帧内坐标是<b>权威值</b>，`translation`（根帧缓存视图）在 1e26 m 处
 *       会把它整个吸收（该量级 ulp = 2.2e10 m）；</li>
 *   <li>{@code cosmosBodyAssignFrameLocal} 是唯一正确入口——从根帧坐标反推
 *       （{@code cosmos_body_assign_frame}）在 1e26 处只会得到 0。</li>
 * </ul>
 *
 * 编译：javac（独立于应用类路径）；运行：java MPSNative /path/to/lib。
 */
public final class MPSNative {
    private MPSNative() {}

    // ── Cosmos world lifecycle ──────────────────────────────────────────
    public static native long cosmosWorldCreate(double dt, int solverIterations, int ccdSubsteps,
            int orbitIntegration, int verletSubsteps, double nBodySofteningSq);
    public static native void cosmosWorldDestroy(long world);
    public static native int cosmosWorldStep(long world, double dt);
    public static native long cosmosSatelliteBuilder(double mass, double px, double py, double pz,
            double vx, double vy, double vz, double radius);
    public static native void cosmosBuilderDestroy(long builder);
    public static native long cosmosWorldInsertBody(long world, long builder);
    public static native int cosmosBodyTranslationOut(long world, long body, long outTranslation);

    // ── 参考系图 / 帧作用域（ADR-0049 / ADR-0050）──────────────────────
    /** 新建根帧，返回帧 id（>= 1；0 = 失败）。 */
    public static native int cosmosFrameAddRoot(long world);
    /** 在 parent 下建子帧，原点相对父帧偏移 (dx,dy,dz) 米。 */
    public static native int cosmosFrameAddChild(long world, int parent,
            double dx, double dy, double dz);
    /** 把刚体登记到 frame 下，帧内坐标由调用方给（多尺度场景的正确入口）。 */
    public static native int cosmosBodyAssignFrameLocal(long world, long body, int frame,
            double lx, double ly, double lz);
    /** 取消帧作用域。返回 1 = 取消了，0 = 本来就没有。 */
    public static native int cosmosBodyDetachFrame(long world, long body);
    /** 取帧内位置（3×f64）。返回 1 = 帧内坐标，0 = 根帧坐标。 */
    public static native int cosmosBodyFrameLocalOut(long world, long body, long outXyz);
    /** 刚体所属帧 id（1 起）；不带帧返回 0。 */
    public static native int cosmosBodyFrameId(long world, long body);
    /** 带帧刚体数。 */
    public static native int cosmosWorldFramedBodyCount(long world);
    /** 帧数（含根帧）。 */
    public static native int cosmosWorldFrameCount(long world);
    /** 两体位移（在最近公共祖先里算）。返回 0 = 成功，其余为 COSMOS_FRAME_* 码。 */
    public static native int cosmosSeparationBetweenBodies(long world, long a, long b, long outXyz);

    // 状态码（与 cosmos.h 的 COSMOS_FRAME_* 逐值一致）。
    private static final int FRAME_OK = 0;
    private static final int FRAME_UNKNOWN_FRAME = 1001;
    private static final int FRAME_NON_FINITE = 1004;
    private static final int FRAME_DIFFERENT_ROOT = 1006;

    private static void check(boolean condition, String message) {
        if (!condition) throw new AssertionError(message);
    }

    /** 读第 {@code index} 个 f64 槽（blob 按 8 字节一个 double 布局）。 */
    private static double slot(MemorySegment segment, long index) {
        return segment.get(JAVA_DOUBLE, 8L * index);
    }

    public static void main(String[] args) {
        System.load(args[0]);
        // orbitIntegration = 0（RapierForce 之外的显式路径；P2 用 Verlet）。
        // 0 = RapierForce 会拒绝帧作用域，fixture 里要的是 Verlet 的默认值，
        // 故这里显式传 1。
        long world = cosmosWorldCreate(1.0, 4, 0, 1, 1, 0.0);
        check(world != 0, "cosmos world creation failed");
        try (Arena arena = Arena.ofConfined()) {
            MemorySegment xyz = arena.allocate(8 * 3, 8);
            MemorySegment translation = arena.allocate(8 * 3, 8);

            // ── 帧图：根 → 星系(1e26) → 恒星(1e16) ──────────────────────
            int root = cosmosFrameAddRoot(world);
            check(root == 1, "first root frame must be 1 (0 is the failure sentinel), got " + root);
            check(cosmosWorldFrameCount(world) == 1, "frame count after one root");

            int galaxy = cosmosFrameAddChild(world, root, 1.0e26, 0, 0);
            check(galaxy == 2, "child frame id");
            int star = cosmosFrameAddChild(world, galaxy, 1.0e16, 0, 0);
            check(star == 3, "grandchild frame id");
            check(cosmosWorldFrameCount(world) == 3, "frame count after three frames");

            // 非有限偏移被拒绝（0 = 失败哨兵）。
            check(cosmosFrameAddChild(world, root, Double.NaN, 0, 0) == 0,
                    "NaN frame origin must be rejected");
            // 伪造的父帧 id → UNKNOWN_FRAME 状态码。
            check(cosmosFrameAddChild(world, 9999, 1.0, 0, 0) == FRAME_UNKNOWN_FRAME,
                    "bogus parent must report UNKNOWN_FRAME");

            // ── 帧作用域：把飞船放进恒星帧，帧内坐标 7e6 ────────────────
            long builder = cosmosSatelliteBuilder(1000.0, 0, 0, 0, 0, 7.5e3, 0, 0.1);
            check(builder != 0, "builder failed");
            long ship = cosmosWorldInsertBody(world, builder);
            check(ship != 0, "body insert failed");

            check(cosmosBodyFrameId(world, ship) == 0, "fresh body has no frame");
            check(cosmosWorldFramedBodyCount(world) == 0, "no framed bodies yet");

            check(cosmosBodyAssignFrameLocal(world, ship, star, 7.0e6, 0, 0) == FRAME_OK,
                    "assign frame local");
            check(cosmosBodyFrameId(world, ship) == star, "body frame id");
            check(cosmosWorldFramedBodyCount(world) == 1, "one framed body");

            // 帧内坐标：返回 1，值是 7e6。
            check(cosmosBodyFrameLocalOut(world, ship, xyz.address()) == 1,
                    "framed body must report frame-local coordinates");
            check(slot(xyz, 0) == 7.0e6, "frame-local x must survive exactly, got " + slot(xyz, 0));

            // 根帧缓存视图：1e26 + 1e16 处，7e6 被完全吸收。
            check(cosmosBodyTranslationOut(world, ship, translation.address()) == 1,
                    "translation read");
            check(slot(translation, 0) == 1.0e26 + 1.0e16,
                    "root view absorbs the 7000 km offset, got " + slot(translation, 0));

            // 步进：帧内坐标必须真的动了（这才是多尺度可用的证据）。
            // 本 fixture 不注册天体源，所以是纯速度漂移——这恰好把「帧内积分
            // 通路确实在跑」与「引力是否正确」两件事解耦；后者由 Rust 侧
            // `frame_scope.rs` 的 `framed_trajectory_is_bit_identical_to_root_equivalent`
            // 逐位钉住。
            check(cosmosBodyFrameLocalOut(world, ship, xyz.address()) == 1, "pre-step read");
            double localBefore = slot(xyz, 1);
            check(cosmosWorldStep(world, 1.0) > 0, "step must advance");
            check(cosmosBodyFrameLocalOut(world, ship, xyz.address()) == 1, "post-step read");
            double localAfter = slot(xyz, 1);
            check(localAfter - localBefore > 1.0,
                    "frame-local y must drift under velocity 7.5e3 m/s, "
                            + localBefore + " -> " + localAfter);

            // ── 跨树：另一棵树的体与它没有公共坐标 ───────────────────────
            int otherRoot = cosmosFrameAddRoot(world);
            check(otherRoot == 4, "second root id");
            long other = cosmosWorldInsertBody(world,
                    cosmosSatelliteBuilder(1000.0, 0, 0, 0, 0, 0, 0, 0.1));
            check(cosmosBodyAssignFrameLocal(world, other, otherRoot, 0, 0, 0) == FRAME_OK,
                    "assign second root");
            check(cosmosSeparationBetweenBodies(world, other, ship, xyz.address())
                            == FRAME_DIFFERENT_ROOT,
                    "separate roots have no common coordinates");

            // 同树两体（都划到恒星帧）的位移是帧内差值。
            long mate = cosmosWorldInsertBody(world,
                    cosmosSatelliteBuilder(1000.0, 0, 0, 0, 0, 0, 0, 0.1));
            check(cosmosBodyAssignFrameLocal(world, mate, star, 7.0e6 + 100.0, 0, 0) == FRAME_OK,
                    "assign mate");
            check(cosmosSeparationBetweenBodies(world, mate, ship, xyz.address()) == FRAME_OK,
                    "same-frame separation");
            check(slot(xyz, 0) == 100.0, "same-frame separation is the local difference");

            // ── 取消帧作用域回到根帧路径 ────────────────────────────────
            check(cosmosBodyDetachFrame(world, ship) == 1, "detach must succeed once");
            check(cosmosBodyDetachFrame(world, ship) == 0, "detach twice returns 0");
            check(cosmosBodyFrameId(world, ship) == 0, "detached body has no frame");
            check(cosmosWorldFramedBodyCount(world) == 2, "two framed bodies remain (other + mate)");

            // 帧内坐标非有限 → NON_FINITE 状态码。
            check(cosmosBodyAssignFrameLocal(world, ship, star, Double.POSITIVE_INFINITY, 0, 0)
                            == FRAME_NON_FINITE,
                    "infinite frame-local position must be rejected");

            System.out.println("JNI cosmos reference-frame smoke test passed");
        } finally {
            cosmosWorldDestroy(world);
        }
    }
}
