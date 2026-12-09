package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;

import static java.lang.foreign.ValueLayout.JAVA_DOUBLE;
import static org.polaris2023.mps.MPSNative.*;

/** Program half of the debug-recording JNI smoke fixture: ring buffer export and blob decoding. */
public final class MPSTest {
    private static void check(boolean condition, String message) {
        if (!condition) throw new AssertionError(message);
    }

    /** 读第 {@code index} 个 f64 槽。 */
    private static double slot(MemorySegment segment, long index) {
        return segment.get(JAVA_DOUBLE, 8L * index);
    }

    public static void main(String[] args) {
        System.load(args[0]);
        long world = worldCreate(0, -9.81, 0);
        check(world != 0, "world creation failed");
        try (Arena arena = Arena.ofConfined()) {
            long builder = rigidBodyBuilderCreate(0);
            rigidBodyBuilderSetTranslation(builder, 0, 10, 0);
            long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
            check(body != 0, "body insert failed");

            // 录制 5 帧，环容量 3 → 保留 3、丢 2。
            check(debugRecordingStart(world, 3) == 0, "start ok (ERR_OK=0)");
            for (int i = 0; i < 5; i++) {
                worldStep(world, 1.0 / 60.0);
                debugRecordingCapture(world);
            }
            int retained = debugRecordingStop(world);
            check(retained == 3, "ring keeps last 3 frames, got " + retained);

            // 两段式导出。
            int slots = debugRecordingExport(world, 0, 0);
            check(slots > 0, "size query");
            MemorySegment blob = arena.allocate(8L * slots, 8);
            int written = debugRecordingExport(world, blob.address(), slots);
            check(written == slots, "export fills exactly");

            // 头部解码：frame_count=3、dropped=2、首帧 magic = MPSDR01。
            int frameCount = (int) slot(blob, 0);
            int dropped = (int) slot(blob, 1);
            check(frameCount == 3, "frame count");
            check(dropped == 2, "dropped count");
            long magic = Double.doubleToRawLongBits(slot(blob, 2));
            check(magic == 0x4D50534452303131L, "v1 magic MPSDR01, got " + Long.toHexString(magic));
            int bodyCount = (int) slot(blob, 3);
            check(bodyCount == 1, "one dynamic body");
            double dt = slot(blob, 4);
            check(Math.abs(dt - 1.0 / 60.0) < 1e-12, "frame dt");

            // 逐帧读接口也能取到。
            MemorySegment frame = arena.allocate(8 * 32, 8);
            int frameSlots = debugRecordingFrame(world, 0, frame.address(), 32);
            check(frameSlots > 0, "frame read");
            check((int) slot(frame, 0) == 1, "frame body count");

            check(debugRecordingDrop(world) == 0, "drop ok");
            check(abiLastErrorCode() == 0, "no error leaked");
            System.out.println("JNI debug-recording smoke test passed");
        } finally {
            worldDestroy(world);
        }
    }
}
