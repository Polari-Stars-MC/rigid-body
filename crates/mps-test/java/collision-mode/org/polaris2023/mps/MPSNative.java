package org.polaris2023.mps;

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
    /** Stored CCD flag, read back after `rigidBodyEnableCcd`; false is also the failure answer. */
    public static native boolean rigidBodyGetCcdEnabled(long world, long body);
    public static native boolean rigidBodyEnableCcd(long world, long body, int enabled);
    public static native boolean rigidBodyAddTorque(long world, long body, double x, double y, double z, int wakeUp);
    /** Writes the queued torque (3 x double) into the native address; returns 1 on success, 0 on failure. */
    public static native int rigidBodyGetTorqueOut(long world, long body, long outTorque);
    public static native long jointBuilderCreate(int jointType, double ax, double ay, double az, double b, double c);
    public static native void jointBuilderSetLimits(long builder, int axis, double min, double max);
    public static native void jointBuilderSetMotorPosition(long builder, int axis, double targetPos, double stiffness, double damping);
    public static native long worldInsertImpulseJoint(long world, long body1, long body2, long builder, int wakeUp);
    /** 13 x double: mask, then (min, max) per axis LinX, LinY, LinZ, AngX, AngY, AngZ. */
    public static native int worldJointLimitsOut(long world, long joint, long out);
    /** 37 x double: mask, then (targetPos, targetVel, stiffness, damping, maxForce, model) per axis. */
    public static native int worldJointMotorOut(long world, long joint, long out);
    public static native long colliderBuilderCreate(int type, double x, double y, double z);
    public static native long colliderBuilderCreateCompoundBoxesArray(double[] boxes, int count);
    public static native void colliderBuilderDestroy(long builder);
    public static native int abiLastErrorCode();
}
