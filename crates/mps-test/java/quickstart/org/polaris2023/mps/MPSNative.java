package org.polaris2023.mps;

/**
 * The declarations the quickstart host needs, and nothing else.
 *
 * <p>The JNI symbol for a declaration is
 * {@code Java_org_polaris2023_mps_MPSNative_<name>}, so this class must be named
 * exactly {@code org.polaris2023.mps.MPSNative}: a different package or class
 * name only fails at run time, as an {@code UnsatisfiedLinkError}.
 *
 * <p>These are a hand-maintained copy of the canonical JNI surface that
 * {@code crates/mps-jni} exports through its {@code jni!} macros. The set below is
 * a subset - a host only declares what it calls - but every name, return type and
 * argument type must match the export exactly.
 * {@code mps-test}'s {@code quickstart_declarations_match_the_canonical_export_list}
 * compares this file against the canonical list, so a drift here is a failing
 * test rather than a {@code NoSuchMethodError} in a host's first run.
 *
 * <p>The {@code JNIEnv} and {@code jclass} parameters of the array-returning
 * entries are injected by the JVM and do not appear here.
 */
public final class MPSNative {
    private MPSNative() {}

    // --- lifecycle ---------------------------------------------------------

    /** Creates a world with the given gravity; returns 0 on failure. */
    public static native long worldCreate(double gravityX, double gravityY, double gravityZ);

    /**
     * Destroys a world created by {@link #worldCreate}.
     *
     * <p>Returns {@code void}, so the outcome is only visible through
     * {@link #abiLastErrorCode()}: a second destroy of the same handle is refused
     * with {@code ERR_INVALID_ARGUMENT} instead of freeing the allocation twice.
     */
    public static native void worldDestroy(long world);

    /** Advances the simulation by {@code deltaSeconds}, which must be in (0, 1]. */
    public static native void worldStep(long world, double deltaSeconds);

    // --- bodies ------------------------------------------------------------

    /**
     * Creates a body builder for a {@code BodyStatus} tag: 0 dynamic, 1 fixed,
     * 2 kinematic position-based, 3 kinematic velocity-based.
     */
    public static native long rigidBodyBuilderCreate(int status);

    /** Sets the builder's world-space translation; the builder is consumed by the build. */
    public static native void rigidBodyBuilderSetTranslation(long builder, double x, double y, double z);

    /** Builds the body and consumes the builder. Returns -1 on failure. */
    public static native long rigidBodyBuilderBuild(long builder);

    /** Inserts the built body into the world and consumes the build. */
    public static native long worldInsertRigidBody(long world, long memoryHandle);

    /**
     * Reads the body's world-space translation as a fresh 3-element array
     * ({@code x, y, z}), or {@code null} when the call was refused.
     */
    public static native double[] rigidBodyGetTranslation(long world, long body);

    // --- colliders ---------------------------------------------------------

    /**
     * Creates a collider builder for a {@code ShapeType} tag: 0 ball, 1 cuboid,
     * 2 capsule-y, 3 capsule-x, 4 capsule-z, 5 cylinder, ... A cuboid takes its half
     * extents in {@code a}, {@code b}, {@code c}.
     */
    public static native long colliderBuilderCreate(int shapeType, double a, double b, double c);

    /** Builds the collider and consumes the builder. Returns -1 on failure. */
    public static native long colliderBuilderBuild(long builder);

    /**
     * Inserts the built collider into the world as a child of {@code parent} and
     * consumes the build; the parent must be a body handle.
     */
    public static native long worldInsertColliderWithParent(long world, long memoryHandle, long parent);

    // --- diagnostics -------------------------------------------------------

    /** The {@code mps-ffm} top-level ABI version this library exports. */
    public static native int abiVersion();

    /** Checks whether the optional native mode with this id is loadable. */
    public static native boolean modeAvailable(int mode);

    /** The thread-local error code of the last failing call; 0 means no error. */
    public static native int abiLastErrorCode();

    /** Clears the thread-local error slot so a check cannot read a stale code. */
    public static native void abiClearLastError();
}
