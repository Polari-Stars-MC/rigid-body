package org.polaris2023.mps;

/**
 * JNI smoke fixture — compound baker + Java-side chunk cache integration.
 *
 * 烘一次 → 缓存 → 从缓存重建 collider（chunk 重载路径）：这是
 * voxelBakeBoxes + colliderBuilderCreateCompoundBoxes 的预期接法。
 * MC 集成时把 {@code VoxelBakeCache} 挂在 chunk 存储上，键 = chunk 坐标。
 *
 * 内存读写一律走 {@code segment.get/set(ValueLayout, long, …)}：{@code MemorySegment}
 * 没有 {@code getDouble(long)} / {@code setDouble(long,double)} 这类按索引的便捷方法。
 *
 * This half also declares the character-controller read-back surface: the C ABI
 * can write every {@code KinematicCharacterController} setting, and the getters
 * are what lets a host prove a write took effect. {@code MPSTest} exercises the
 * set → get round trip once, so the declarations stay attached to a caller.
 */
public final class MPSNative {
    private MPSNative() {}

    public static native int voxelBakeBoxes(long voxels, int sizeX, int sizeY, int sizeZ,
            double voxelSizeX, double voxelSizeY, double voxelSizeZ,
            double originX, double originY, double originZ,
            long outBoxes, int outCount);
    public static native long colliderBuilderCreateCompoundBoxes(long boxData, int boxCount);
    public static native void colliderBuilderDestroy(long builder);
    public static native int abiLastErrorCode();

    public static native long worldCreate(double gravityX, double gravityY, double gravityZ);
    public static native void worldDestroy(long world);
    public static native long characterControllerCreate();
    public static native void characterControllerDestroy(long controller);
    public static native void characterControllerSetUp(long controller, double x, double y, double z);
    public static native void characterControllerSetOffsetAbsolute(long controller, double offset);
    public static native void characterControllerSetSlide(long controller, int slide);
    public static native void characterControllerSetAutostep(long controller, int enabled,
            double maxHeight, double minWidth, int includeDynamicBodies);
    public static native void characterControllerSetSnapToGround(long controller, int enabled,
            double distance);
    public static native void characterControllerSetSlopeAngles(long controller,
            double maxClimbAngle, double minSlideAngle);
    /** Reads back 3 f64 (x, y, z); null when rejected (see {@code abiLastErrorCode}). */
    public static native double[] characterControllerGetUp(long world, long controller);
    /** Reads back the stored offset; -1.0 when rejected. */
    public static native double characterControllerGetOffset(long world, long controller);
    /** 0 = absolute, 1 = relative; -1 when rejected. */
    public static native int characterControllerGetOffsetKind(long world, long controller);
    public static native boolean characterControllerGetSlide(long world, long controller);
    /** Reads back 2 f64 (max_height, min_width; both 0 while autostep is off). */
    public static native double[] characterControllerGetAutostep(long world, long controller);
    /** Reads back 2 f64 (distance, reserved 0.0; both 0 while snapping is off). */
    public static native double[] characterControllerGetSnapToGround(long world, long controller);
    /** Reads back 2 f64 (max_slope_climb_angle, min_slope_slide_angle) in radians. */
    public static native double[] characterControllerGetSlopeAngles(long world, long controller);
    /**
     * Boolean settings as a bit mask: 0x01 slide, 0x02 autostep enabled,
     * 0x04 autostep steps over dynamic bodies, 0x08 snap-to-ground enabled.
     * -1 when rejected.
     */
    public static native int characterControllerGetFlags(long world, long controller);
}
