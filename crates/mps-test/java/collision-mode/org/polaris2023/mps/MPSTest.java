package org.polaris2023.mps;

import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

import static org.polaris2023.mps.MPSNative.*;

/** Program half of the collision-mode JNI smoke fixture: collision policy, runtime settings, regions and body domains. */
public final class MPSTest {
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
