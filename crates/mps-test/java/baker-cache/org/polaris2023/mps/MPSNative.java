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
}
