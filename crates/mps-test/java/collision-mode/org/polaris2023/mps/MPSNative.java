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

    /**
     * Reserves the lock-free pose mirror and switches it on; {@code capacity} caps
     * how many bodies one publish carries. Returns false for a null/stale world and
     * for a capacity outside 1..=MAX_MIRROR_BODIES (0 included). Takes the world
     * gate, so enable it before stepping.
     */
    public static native boolean worldMirrorEnable(long world, int capacity);

    /** Switches the pose mirror off; later pose reads answer 0 with error 5 (unsupported). */
    public static native boolean worldMirrorDisable(long world);

    /** Tick of the last completed mirror publish, 0 while the mirror is off or before the first step. */
    public static native long worldMirrorTick(long world);

    /** Writes 7 doubles (translation xyz, rotation wxyz) into the native address; returns 7 on success. */
    public static native int worldBodyPoseMirror(long world, long body, long outValues, int capacity);

    /**
     * Writes the 7-value pose interpolated between the two most recent publishes:
     * alpha 0 is the previous tick, 1 the current one (both bit-exact), and the
     * value is clamped to [0, 1].
     */
    public static native int worldMirrorPoseBlend(long world, long body, double alpha, long outValues, int capacity);

    /**
     * Enables the lock-free command ingress with the given slot count (rounded up to
     * a power of two). While it is on, force and torque writes queue a command for
     * the next step instead of taking the world gate.
     */
    public static native boolean worldIngressEnable(long world, int capacity);

    /** Disables the ingress; commands already queued are still applied by the next step. */
    public static native boolean worldIngressDisable(long world);

    /** Commands queued on the ingress ring but not yet applied; 0 without a world or ring. */
    public static native int worldIngressPending(long world);

    /**
     * Creates the shared-memory arena (one per world). Writes the base address and
     * the total size as two 64-bit values into the native buffer at
     * {@code outAddress} / {@code outSize}. Returns true on success; false leaves
     * the error code in {@code abiLastErrorCode()}.
     *
     * <p>An arena is allocated once and never resized. Asking for different
     * capacities means {@code worldDestroySharedArena} followed by another create,
     * which is a new allocation: the address and the size must be fetched again
     * ({@code worldArenaDescriptor}) and every mapped buffer rebuilt.
     */
    public static native boolean worldCreateSharedArena(long world, int maxBodies, int maxColliders, int maxEvents, int maxCommands, long outAddress, long outSize);

    /**
     * Destroys the arena. Every mapped buffer dies with it: release the
     * {@code ByteBuffer} / {@code MemorySegment} first, never after.
     */
    public static native void worldDestroySharedArena(long world);

    /** Base address of the live arena, or 0. A single-word read: do not pair it with the size to map. */
    public static native long worldGetSharedArenaAddress(long world);

    /** Total logical size of the live arena, or 0. A single-word read: do not pair it with the address to map. */
    public static native long worldGetSharedArenaSize(long world);

    /**
     * One atomic arena snapshot: writes {@code [address, size, epoch]} as three
     * consecutive 64-bit values at {@code out} and returns 3.
     *
     * <p>This is the call to use before mapping the arena. The two single-word
     * getters take the world gate separately, so a {@code worldDestroySharedArena}
     * + {@code worldCreateSharedArena} on another thread can land between them and
     * hand a host a new address with the old size.
     *
     * <p>{@code epoch} identifies the allocation: it starts at 0 on create, grows
     * by one per {@code worldStep} publication, and starts over when the arena is
     * recreated. A smaller value than the one last accepted (or a changed
     * address/size) means a cached mapping belongs to a previous arena. Failure
     * returns 0 with {@code abiLastErrorCode()}: 1 = null world or null buffer,
     * 4 = capacity below 3 (a negative capacity becomes 0), 3 = no live arena.
     */
    public static native int worldArenaDescriptor(long world, long out, int capacity);

    public static native int abiLastErrorCode();
}
