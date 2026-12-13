package org.polaris2023.mps;

/**
 * JNI smoke fixture — recording v2 event sections: Java-side consumption.
 *
 * 录制开启事件段后逐帧解码碰撞/接触力事件——MC 集成时这是音效/粒子触发
 * 和碰撞伤害计算的输入源。与 {@code debug-recording} 互补：那里验证 blob
 * 头部与 v1 兼容，这里验证事件段语义。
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
    public static native long worldInsertCollider(long world, long memoryHandle);
    public static native long worldInsertColliderWithParent(long world, long memoryHandle, long parent);
    public static native long colliderBuilderCreate(int shapeType, double a, double b, double c);
    public static native long colliderBuilderBuild(long builder);
    public static native boolean worldApplyRuntimeSettings(long world, int iterations, int substeps,
            int collision, int contact, int ccd, int sleeping);
    public static native int abiLastErrorCode();

    public static native int debugRecordingStart(long world, int maxFrames);
    public static native int debugRecordingCapture(long world);
    public static native int debugRecordingStop(long world);
    public static native int debugRecordingDrop(long world);
    public static native int debugRecordingExport(long world, long out, int outLen);
    public static native int debugRecordingEnableEvents(long world, int enable);

    // Push listeners (s109): the object is pinned by a JNI global reference and
    // called from inside worldStep. `null` unregisters one event kind;
    // worldClearEventListeners unregisters both and restores poll-only dispatch.
    public static native boolean worldSetCollisionListener(long world, Object listener);
    public static native boolean worldSetContactForceListener(long world, Object listener);
    public static native boolean worldClearEventListeners(long world);
}
