package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;

import static java.lang.foreign.ValueLayout.JAVA_DOUBLE;
import static org.polaris2023.mps.MPSNative.*;

/** Program half of the cosmos-floating-origin JNI smoke fixture: auto-recenter and manual recenter. */
public final class MPSTest {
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

            // ── Flight principal inertia ────────────────────────────────
            // No JNI entry creates a flight controller yet (its configuration struct is
            // C-only), so these three calls exercise the documented "no controller"
            // answers: ERR_NOT_FOUND for the two setters and 0-with-error for the read.
            // Their purpose here is the binding itself — that the symbols exist and the
            // signatures match the C surface — not a trim.
            MemorySegment inertia = arena.allocate(8 * 3, 8);
            check(cosmosFlightSetPrincipalInertia(world, ship, 4.0e5, 4.0e5, 8.0e5) == 3,
                    "storing a principal inertia needs a flight controller");
            check(cosmosFlightClearPrincipalInertia(world, ship) == 3,
                    "there is no controller whose override could be cleared");
            inertia.set(JAVA_DOUBLE, 0, -1.0);
            inertia.set(JAVA_DOUBLE, 8, -1.0);
            inertia.set(JAVA_DOUBLE, 16, -1.0);
            check(cosmosFlightPrincipalInertiaOut(world, ship, inertia.address()) == 0,
                    "a body without a controller has no inertia in effect");
            check(slot(inertia, 0) == -1.0 && slot(inertia, 1) == -1.0 && slot(inertia, 2) == -1.0,
                    "a failed read must leave the buffer untouched");
            check(cosmosFlightPrincipalInertiaOut(world, ship, 0) == 1,
                    "a null output buffer is ERR_NULL_POINTER");
            check(cosmosFlightSetPrincipalInertia(0, ship, 1.0, 1.0, 1.0) == 1,
                    "a null world is ERR_NULL_POINTER");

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
