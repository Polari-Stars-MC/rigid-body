package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

import static org.polaris2023.mps.MPSNative.*;

/** Program half of the collision-mode JNI smoke fixture: collision policy, runtime settings, regions, body domains, and the body/joint read-back entries. */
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
            // ABI read-back entries: CCD flag, queued torque and the stored
            // joint limits/motor are readable, not only writable.
            try (Arena arena = Arena.ofConfined()) {
                check(rigidBodyGetCcdEnabled(world, body) == false, "a fresh body must start without CCD");
                check(rigidBodyEnableCcd(world, body, 1), "ccd enable failed");
                check(rigidBodyGetCcdEnabled(world, body), "ccd read-back failed");
                check(!rigidBodyGetCcdEnabled(world, 0) && abiLastErrorCode() == 3, "a dead body must be refused");
                check(rigidBodyEnableCcd(world, body, 0), "ccd disable failed");
                check(rigidBodyGetCcdEnabled(world, body) == false, "ccd disable not read back");

                MemorySegment torque = arena.allocate(ValueLayout.JAVA_DOUBLE, 3);
                check(rigidBodyAddTorque(world, body, 0.0, 3.0, 0.0, 1), "torque add failed");
                check(rigidBodyGetTorqueOut(world, body, torque.address()) == 1, "torque read failed");
                check(torque.getAtIndex(ValueLayout.JAVA_DOUBLE, 0) == 0.0
                        && torque.getAtIndex(ValueLayout.JAVA_DOUBLE, 1) == 3.0
                        && torque.getAtIndex(ValueLayout.JAVA_DOUBLE, 2) == 0.0,
                        "torque read-back mismatch: " + torque.getAtIndex(ValueLayout.JAVA_DOUBLE, 1));

                long anchor = worldInsertRigidBody(world, rigidBodyBuilderBuild(rigidBodyBuilderCreate(1)));
                check(anchor != -1, "joint anchor body insertion failed");
                long hingeBuilder = jointBuilderCreate(1, 0.0, 1.0, 0.0, 0.0, 0.0);
                check(hingeBuilder != -1, "revolute joint builder failed");
                jointBuilderSetLimits(hingeBuilder, 3, -0.2, 0.2);
                jointBuilderSetMotorPosition(hingeBuilder, 3, 1.0, 50.0, 20.0);
                long hinge = worldInsertImpulseJoint(world, anchor, body, hingeBuilder, 1);
                check(hinge != -1, "joint insertion failed: " + abiLastErrorCode());
                MemorySegment limits = arena.allocate(ValueLayout.JAVA_DOUBLE, 13);
                check(worldJointLimitsOut(world, hinge, limits.address()) == 13, "limit read failed");
                check(limits.getAtIndex(ValueLayout.JAVA_DOUBLE, 0) == 8.0, "a revolute limit must live on AngX");
                check(limits.getAtIndex(ValueLayout.JAVA_DOUBLE, 7) == -0.2
                        && limits.getAtIndex(ValueLayout.JAVA_DOUBLE, 8) == 0.2, "limit read-back mismatch");
                MemorySegment motors = arena.allocate(ValueLayout.JAVA_DOUBLE, 37);
                check(worldJointMotorOut(world, hinge, motors.address()) == 37, "motor read failed");
                check(motors.getAtIndex(ValueLayout.JAVA_DOUBLE, 0) == 8.0, "a revolute motor must live on AngX");
                check(motors.getAtIndex(ValueLayout.JAVA_DOUBLE, 19) == 1.0
                        && motors.getAtIndex(ValueLayout.JAVA_DOUBLE, 21) == 50.0
                        && motors.getAtIndex(ValueLayout.JAVA_DOUBLE, 22) == 20.0,
                        "motor read-back mismatch");

                // The lock-free plumbing, driven end to end from Java: the mirror
                // is enabled, a step publishes it, the pose is read back, and both
                // rings are switched off again.
                check(!worldMirrorEnable(world, 0) && abiLastErrorCode() == 2, "zero mirror capacity accepted");
                check(worldMirrorEnable(world, 4), "mirror enable failed");
                check(worldMirrorTick(world) == 0, "nothing is published before a step runs");
                worldStep(world, 0.01);
                check(worldMirrorTick(world) > 0, "a step must publish a mirror tick");
                MemorySegment pose = arena.allocate(ValueLayout.JAVA_DOUBLE, 7);
                MemorySegment blend = arena.allocate(ValueLayout.JAVA_DOUBLE, 7);
                check(worldBodyPoseMirror(world, body, pose.address(), 7) == 7, "mirror pose read failed");
                for (int i = 0; i < 3; i++) {
                    check(Double.isFinite(pose.getAtIndex(ValueLayout.JAVA_DOUBLE, i)),
                            "mirror translation must be finite");
                }
                double norm = 0.0;
                for (int i = 3; i < 7; i++) {
                    double component = pose.getAtIndex(ValueLayout.JAVA_DOUBLE, i);
                    norm += component * component;
                }
                check(Math.abs(norm - 1.0) < 1e-9, "mirror rotation must be a unit quaternion");
                check(worldMirrorPoseBlend(world, body, 1.0, blend.address(), 7) == 7, "mirror blend read failed");
                for (int i = 0; i < 7; i++) {
                    check(pose.getAtIndex(ValueLayout.JAVA_DOUBLE, i) == blend.getAtIndex(ValueLayout.JAVA_DOUBLE, i),
                            "alpha 1 must be the current tick bit for bit");
                }
                check(worldBodyPoseMirror(world, body, pose.address(), 6) == 0 && abiLastErrorCode() == 2,
                        "a six-value buffer accepted");
                check(worldMirrorDisable(world), "mirror disable failed");
                check(worldBodyPoseMirror(world, body, pose.address(), 7) == 0 && abiLastErrorCode() == 5,
                        "a disabled mirror must refuse");

                // The ingress: a queued torque shows up as pending and the step
                // applies it, so the ring is empty again afterwards.
                check(!worldIngressEnable(world, 0) && abiLastErrorCode() == 2, "zero ingress capacity accepted");
                check(worldIngressEnable(world, 16), "ingress enable failed");
                check(rigidBodyAddTorque(world, body, 0.0, 1.0, 0.0, 1), "queued torque failed");
                check(worldIngressPending(world) == 1, "the queued command must be pending");
                worldStep(world, 0.01);
                check(worldIngressPending(world) == 0, "the step must drain the ring");
                check(worldIngressDisable(world), "ingress disable failed");
                check(rigidBodyAddTorque(world, body, 0.0, 1.0, 0.0, 1), "direct torque failed");

                // The shared-arena descriptor: address, size and publication
                // epoch from ONE call, so a host never maps the address of one
                // allocation with the size of another. The two single-word
                // getters take the world gate separately and are only safe for
                // diagnostics on an arena the host already knows is current.
                //
                // LIFE-CYCLE: a ByteBuffer / MemorySegment mapped over the arena
                // (worldGetArenaDirectByteBuffer, or a manual map of the
                // descriptor) is valid only while that arena is alive. Release it
                // BEFORE worldDestroySharedArena; after the next
                // worldCreateSharedArena it is a different allocation and the
                // descriptor must be fetched again, even if the address looks
                // unchanged. The epoch is what makes that identifiable: it starts
                // at 0 for a fresh allocation, moves by one per worldStep, and
                // resets when the arena is recreated.
                MemorySegment arenaOut = arena.allocate(ValueLayout.JAVA_LONG, 2);
                check(worldCreateSharedArena(world, 8, 8, 32, 32, arenaOut.address(), arenaOut.address() + 8),
                        "arena creation failed: " + abiLastErrorCode());
                long arenaAddress = arenaOut.getAtIndex(ValueLayout.JAVA_LONG, 0);
                long arenaSize = arenaOut.getAtIndex(ValueLayout.JAVA_LONG, 1);
                check(arenaAddress != 0 && arenaSize != 0, "arena creation reported an empty arena");
                MemorySegment descriptor = arena.allocate(ValueLayout.JAVA_LONG, 3);
                check(worldArenaDescriptor(world, descriptor.address(), 3) == 3, "arena descriptor must fill three values");
                check(descriptor.getAtIndex(ValueLayout.JAVA_LONG, 0) == arenaAddress,
                        "descriptor address does not match the creation out-parameter");
                check(descriptor.getAtIndex(ValueLayout.JAVA_LONG, 1) == arenaSize,
                        "descriptor size does not match the creation out-parameter");
                check(descriptor.getAtIndex(ValueLayout.JAVA_LONG, 0) == worldGetSharedArenaAddress(world),
                        "descriptor address disagrees with worldGetSharedArenaAddress");
                check(descriptor.getAtIndex(ValueLayout.JAVA_LONG, 1) == worldGetSharedArenaSize(world),
                        "descriptor size disagrees with worldGetSharedArenaSize");
                check(descriptor.getAtIndex(ValueLayout.JAVA_LONG, 2) == 0,
                        "a fresh arena must not have published anything yet");
                worldStep(world, 0.01);
                check(worldArenaDescriptor(world, descriptor.address(), 3) == 3, "descriptor read after a step failed");
                check(descriptor.getAtIndex(ValueLayout.JAVA_LONG, 0) == arenaAddress
                        && descriptor.getAtIndex(ValueLayout.JAVA_LONG, 1) == arenaSize,
                        "the address and size are fixed while the arena lives");
                check(descriptor.getAtIndex(ValueLayout.JAVA_LONG, 2) == 1,
                        "one worldStep must advance the epoch by exactly one");
                check(worldArenaDescriptor(world, descriptor.address(), 2) == 0 && abiLastErrorCode() == 4,
                        "a two-value buffer must be refused as a capacity error");
                check(worldArenaDescriptor(world, descriptor.address(), -1) == 0 && abiLastErrorCode() == 4,
                        "a negative capacity must be refused as a capacity error");
                check(worldArenaDescriptor(world, 0, 3) == 0 && abiLastErrorCode() == 1,
                        "a null descriptor buffer must be refused as a null pointer");
                worldDestroySharedArena(world);
                check(worldArenaDescriptor(world, descriptor.address(), 3) == 0 && abiLastErrorCode() == 3,
                        "a destroyed arena must answer not-found instead of a zeroed descriptor");
            }
            System.out.println("JNI collision mode smoke test passed");
        } finally {
            colliderBuilderDestroy(simple);
            colliderBuilderDestroy(compound);
            worldDestroy(world);
        }
    }
}
