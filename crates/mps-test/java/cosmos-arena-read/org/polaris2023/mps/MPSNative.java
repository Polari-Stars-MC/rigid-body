package org.polaris2023.mps;

/**
 * Standalone JNI smoke fixture for the cosmos shared arena's version-5 reader
 * contract; compile separately from the application class.
 *
 * <p>The arena is the one surface a renderer touches every frame without a
 * single FFI call: the engine writes body slots, the host reads them, and the
 * header carries the cross-slot frame generation that says whether the slots a
 * host just read belong to one step. This fixture is the host half of that
 * protocol - it never asserts anything the Rust writer tests already pin down
 * from the inside, only what a reader can observe through the published
 * offsets.
 *
 * <p>The program lives in {@code MPSTest}; this file is declarations only.
 */
public final class MPSNative {
    private MPSNative() {}

    // ── World lifetime ──────────────────────────────────────────────────
    public static native long cosmosWorldCreate(double dt, int solverIterations, int ccdSubsteps,
            int orbitIntegration, int verletSubsteps, double nBodySofteningSq);
    public static native void cosmosWorldDestroy(long world);
    public static native int cosmosWorldStep(long world, double dt);
    public static native int abiLastErrorCode();

    // ── Bodies ──────────────────────────────────────────────────────────
    public static native long cosmosSatelliteBuilder(double mass, double px, double py, double pz,
            double vx, double vy, double vz, double radius);
    public static native long cosmosWorldInsertBody(long world, long builder);

    // ── ABI self-check ──────────────────────────────────────────────────
    /**
     * Version of the {@code cosmos.h} symbol surface. {@code abiVersion()} belongs
     * to the mps-ffm probe crate and reports that crate's version, so this is the
     * only way a host that links just the cosmos library can tell which constant
     * semantics it is talking to.
     */
    public static native int cosmosAbiVersion();

    // ── The shared arena ────────────────────────────────────────────────
    public static native boolean cosmosWorldCreateSharedArena(long world, int maxBodies,
            int maxCommands, long outAddress, long outSize);
    public static native void cosmosWorldDestroySharedArena(long world);
    public static native long cosmosWorldGetSharedArenaSegmentCount(long world);
}
