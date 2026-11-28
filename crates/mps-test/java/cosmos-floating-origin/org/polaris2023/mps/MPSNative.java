package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;

import static java.lang.foreign.ValueLayout.JAVA_DOUBLE;

/**
 * JNI smoke fixture — cosmos world: auto-recenter + floating origin.
 *
 * 与 {@code org.polaris2023.mps.rapier.RapierNative} 同款独立冒烟：
 * {@code System.load} 加载 mps 库后依次断言 cosmos 面 API。
 * 编译：javac（独立于应用类路径）；运行：java MPSNative /path/to/lib。
 *
 * 内存读回统一走 {@code segment.get(ValueLayout.JAVA_DOUBLE, index)}：
 * {@code MemorySegment} 从来没有 {@code getDouble(long)} / {@code setDouble(long,double)}
 * 这类按索引的便捷方法，只按 {@code ValueLayout} 取值（见 JDK 25 API 文档里的
 * {@code get(ValueLayout.OfDouble,long)}）。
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

    // ── Floating origin ─────────────────────────────────────────────────
    /** 手动 recenter：以 (px,py,pz) 为新原点，offset 收 3×f64 平移量，返回 1/0。 */
    public static native int cosmosWorldRecenter(long world, double px, double py, double pz, long outOffset);
    /** 自动 recenter：pivot 距原点超 threshold 米才触发。返回 1 = 已平移。 */
    public static native int cosmosWorldAutoRecenter(long world, long pivot, double threshold, long outOffset);

    private static void check(boolean condition, String message) {
        if (!condition) throw new AssertionError(message);
    }

    /** 读第 {@code index} 个 f64 槽（blob 按 8 字节一个 double 布局）。 */
    private static double slot(MemorySegment segment, long index) {
        return segment.get(JAVA_DOUBLE, 8L * index);
    }

    public static void main(String[] args) {
        System.load(args[0]);
        long world = cosmosWorldCreate(1.0, 4, 0, 0, 1, 0.0);
        check(world != 0, "cosmos world creation failed");
        try (Arena arena = Arena.ofConfined()) {
            MemorySegment offset = arena.allocate(8 * 3, 8);
            MemorySegment translation = arena.allocate(8 * 3, 8);

            long builder = cosmosSatelliteBuilder(1000.0, 5.0e6, 0, 0, 0, 0, 0, 0.1);
            check(builder != 0, "builder failed");
            long ship = cosmosWorldInsertBody(world, builder);
            check(ship != 0, "body insert failed");

            // 位置读回（sanity）
            check(cosmosBodyTranslationOut(world, ship, translation.address()) == 1, "translation read");
            check(slot(translation, 0) == 5.0e6, "initial x");

            // auto-recenter：threshold 1e7 > 距离 5e6 → 不触发。
            check(cosmosWorldAutoRecenter(world, ship, 1.0e7, offset.address()) == 0, "below threshold must not fire");
            // threshold 4e6 ≤ 距离 5e6 → 触发，offset = (-5e6, 0, 0)。
            check(cosmosWorldAutoRecenter(world, ship, 4.0e6, offset.address()) == 1, "above threshold must fire");
            check(slot(offset, 0) == -5.0e6 && slot(offset, 1) == 0.0 && slot(offset, 2) == 0.0,
                    "offset = -pivot");
            check(cosmosBodyTranslationOut(world, ship, translation.address()) == 1, "post-recenter read");
            check(slot(translation, 0) == 0.0, "pivot at origin");

            // 非法 threshold：不触发（0 返回），世界不动。
            check(cosmosWorldAutoRecenter(world, ship, 0.0, offset.address()) == 0, "zero threshold rejected");

            // 手动 recenter 仍可用：以任意点重定位。
            check(cosmosWorldRecenter(world, 10.0, 0, 0, offset.address()) == 1, "manual recenter");
            check(slot(offset, 0) == -10.0, "manual offset");

            // 步进正常（recenter 后物理不被破坏）。
            // cosmosWorldStep 返回的是「推进秒数 ×1000」（dt=1.0 → 1000），
            // 负数才是编码后的 StepResult；这里只要求它确实推进了。
            check(cosmosWorldStep(world, 1.0) > 0, "step after recenter");

            System.out.println("JNI cosmos floating-origin smoke test passed");
        } finally {
            cosmosWorldDestroy(world);
        }
    }
}
