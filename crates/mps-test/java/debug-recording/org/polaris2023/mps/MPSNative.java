package org.polaris2023.mps;

/**
 * JNI smoke fixture — debug recording: start/capture/stop/export round trip.
 *
 * 录制环形缓冲全链路：start → 逐帧 capture → stop → export → Java 侧按
 * blob 布局解码（v1 magic + body 表）。这是录制格式契约的 Java 侧校验。
 *
 * blob 读回一律走 {@code segment.get(JAVA_DOUBLE, byteOffset)}：{@code MemorySegment}
 * 没有 {@code getDouble(long)} 这类按索引的便捷方法。
 */
public final class MPSNative {
    private MPSNative() {}

    public static native long worldCreate(double x, double y, double z);
    public static native void worldDestroy(long world);
    public static native void worldStep(long world, double dt);
    public static native long rigidBodyBuilderCreate(int status);
    public static native long rigidBodyBuilderBuild(long builder);
    public static native void rigidBodyBuilderSetTranslation(long builder, double x, double y, double z);
    public static native long worldInsertRigidBody(long world, long body);
    public static native int abiLastErrorCode();

    public static native int debugRecordingStart(long world, int maxFrames);
    public static native int debugRecordingCapture(long world);
    public static native int debugRecordingStop(long world);
    public static native int debugRecordingDrop(long world);
    public static native int debugRecordingExport(long world, long out, int outLen);
    public static native int debugRecordingFrame(long world, int frameIndex, long out, int outLen);
    public static native int debugRecordingEnableEvents(long world, int enable);
}
