package org.polaris2023.mps;

import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/** Standalone JNI smoke fixture; compile separately from the application class. */
public final class MPSNative {
    private MPSNative() {}
    public static native long worldCreateWithCollisionMode(double x, double y, double z, int mode);
    public static native boolean worldSetDefaultCollisionMode(long world, int mode);
    public static native int worldGetDefaultCollisionMode(long world);
    public static native long worldInsertDefaultCollider(long world, long body, long simple, long compound);
    public static native void worldDestroy(long world);
    public static native void worldStep(long world, double dt);
    public static native boolean worldApplyRuntimeSettings(long world, int iterations, int substeps, int collision, int contact, int ccd, int sleeping);
    /**
     * 浮动原点自动重定位（ADR-0046 §2）。pivot 刚体离原点超过 {@code threshold}
     * 米时把全体刚体位姿平移 {@code -pivot}；{@code outOffset} 指向 24 字节
     * native 缓冲（3×f64），收到实际平移量。
     *
     * 返回 1 = 已执行；0 = 未执行。返回 0 时错误细节在 {@code abiLastErrorCode()}：
     * 阈值非法(2) / pivot 句柄已死(3) / 世界含软体-流体-颗粒或录制中(5，
     * 不做半平移)。
     */
    public static native int worldAutoRecenter(long world, long pivot, double threshold, long outOffset);
    public static native int worldSetRegionActive(long world, double x, double y, double z, double radius, boolean active);
    public static native boolean worldSetRegionStepInterval(long world, double x, double y, double z, double radius, int interval);
    public static native int worldWakeRegion(long world, double x, double y, double z, double radius);
    public static native int worldGetRegionBodyCount(long world, double x, double y, double z, double radius);
    public static native boolean rigidBodySetSimulationDomain(long world, long body, int domain);
    public static native int worldSetDomainActive(long world, int domain, boolean active);
    public static native int worldDomainBodyCount(long world, int domain);
    public static native int worldAutoFractureFromContactForces(long world, double scale, long outIds, int outCap);
    public static native int worldGetColliderSetSize(long world);
    public static native long rigidBodyBuilderCreate(int status);
    public static native long rigidBodyBuilderBuild(long builder);
    public static native long worldInsertRigidBody(long world, long body);
    public static native long colliderBuilderCreate(int type, double x, double y, double z);
    public static native long colliderBuilderCreateCompoundBoxesArray(double[] boxes, int count);
    public static native void colliderBuilderDestroy(long builder);
    public static native int abiLastErrorCode();

    private static void check(boolean condition, String message) {
        if (!condition) throw new AssertionError(message);
    }

    public static void main(String[] args) {
        System.load(args[0]);
        long world = worldCreateWithCollisionMode(0, 0, 0, 1);
        check(world != 0, "world creation failed");
        long simple = 0;
        long compound = 0;
        try {
            long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(rigidBodyBuilderCreate(0)));
            check(body != 0, "body insertion failed");
            simple = colliderBuilderCreate(0, 0.5, 0, 0);
            compound = colliderBuilderCreateCompoundBoxesArray(new double[] {
                -0.5, -0.5, -0.5, 0, 0.5, 0.5,
                0, -0.5, -0.5, 0.5, 0.5, 0.5
            }, 2);
            check(simple != 0 && compound != 0, "builder creation failed");
            check(worldInsertDefaultCollider(world, body, simple, 0) != 0, "simple insertion failed");
            check(worldSetDefaultCollisionMode(world, 2), "compound policy failed");
            check(worldInsertDefaultCollider(world, body, 0, compound) != 0, "compound insertion failed");
            check(worldSetDefaultCollisionMode(world, 0), "none policy failed");
            check(worldInsertDefaultCollider(world, body, 0, 0) == 0 && abiLastErrorCode() == 0, "none insertion failed");
            check(worldGetColliderSetSize(world) == 2, "existing colliders changed");
            check(!worldSetDefaultCollisionMode(world, -1), "negative mode accepted");
            check(abiLastErrorCode() == 2, "wrong invalid mode error");
            check(worldGetDefaultCollisionMode(world) == 0, "invalid mode mutated policy");
            worldStep(world, 0.01);
            check(worldApplyRuntimeSettings(world, 4, 1, 0, 0, 0, 1), "runtime configuration failed");
            check(!worldApplyRuntimeSettings(world, 0, 1, 0, 0, 0, 1), "zero iterations accepted");
            check(!worldApplyRuntimeSettings(world, 4, 1, 2, 0, 0, 1), "invalid binary option accepted");
            check(worldGetRegionBodyCount(world, 0, 0, 0, 0) == 1, "region count mismatch");
            check(worldSetRegionStepInterval(world, 0, 0, 0, 0, 2), "region interval failed");
            check(worldSetRegionStepInterval(world, 0, 0, 0, 0, 0) == false && abiLastErrorCode() == 2, "invalid region interval accepted");
            check(worldSetRegionActive(world, 0, 0, 0, 0, false) == 1, "region sleep failed");
            check(worldWakeRegion(world, 0, 0, 0, 0) == 1, "region wake failed");
            check(worldSetRegionActive(world, 0, 0, 0, 0, false) == 1, "region repeat failed");
            ExecutorService pool = Executors.newFixedThreadPool(4);
            try {
                for (int i = 0; i < 4; i++) {
                    final int worker = i;
                    pool.submit(() -> {
                        for (int n = 0; n < 100; n++) {
                            check(worldGetRegionBodyCount(world, worker, 0, 0, 2) >= 0, "region query failed");
                            worldSetRegionActive(world, worker, 0, 0, 2, (n & 1) == 0);
                        }
                    });
                }
                pool.shutdown();
                while (!pool.isTerminated()) { worldStep(world, 0.001); }
            } finally { pool.shutdownNow(); }
            worldStep(world, 0.01);
            // B1 体级模拟域：划入域 1 → 停用（冻结）→ 成员数不变 → 恢复。
            check(rigidBodySetSimulationDomain(world, body, 1), "domain assignment failed");
            check(worldDomainBodyCount(world, 1) == 1, "domain count mismatch");
            // `worldSetDomainActive` returns the number of bodies whose enabled
            // state actually changed, so idempotency is freeze->freeze and
            // thaw->thaw — a freeze->thaw->freeze sequence really does change
            // state again and must return 1.
            check(worldSetDomainActive(world, 1, false) == 1, "domain freeze failed");
            check(worldSetDomainActive(world, 1, false) == 0, "double freeze must be no-op");
            check(worldSetDomainActive(world, 1, true) == 1, "domain thaw failed");
            check(worldSetDomainActive(world, 1, true) == 0, "double thaw must be no-op");
            check(rigidBodySetSimulationDomain(world, body, 0), "domain removal failed");
            check(worldDomainBodyCount(world, 1) == 0, "domain count after removal");
            // B2：接触力→自动碎裂闭环入口（空世界应返回 0 且不报错）。
            check(worldAutoFractureFromContactForces(world, 1.0, 0, 0) == 0, "auto fracture smoke failed");
            System.out.println("JNI collision mode smoke test passed");
        } finally {
            colliderBuilderDestroy(simple);
            colliderBuilderDestroy(compound);
            worldDestroy(world);
        }
    }
}
