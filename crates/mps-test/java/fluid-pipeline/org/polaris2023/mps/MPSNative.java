package org.polaris2023.mps;

/**
 * Standalone JNI smoke fixture for the particle pipeline and one spectral
 * (Tyndall) read-out; compile separately from the application class.
 *
 * <p>The pipeline never runs on its own: it is the part of {@code fluidStep} that
 * builds the SoA cloud, runs the pair stage and the SPH force kernels, and
 * publishes the statistics a host steers on. This fixture drives one small
 * cloud through every step of that path and then asks {@code tyndallSpectralFromWorld}
 * for one RGB light shaft through the same particles, so the {@code ci-jni} job
 * proves the export names rather than only their Rust bodies.
 *
 * <p>Struct outputs are native addresses passed as {@code long}, so the program
 * allocates them off-heap with {@link Arena} and reads the fields it asserts on.
 * The offsets are the {@code repr(C)} layout of the reports; only the leading
 * fields are read, which keeps the fixture stable as reports grow.
 */
public final class MPSNative {
    private MPSNative() {}

    // ── World lifetime ──────────────────────────────────────────────────
    public static native long worldCreate(double gravityX, double gravityY, double gravityZ);
    public static native void worldDestroy(long world);
    public static native int abiLastErrorCode();

    // ── Fluid lifetime and particles ────────────────────────────────────
    public static native int fluidCreate(long world, double gravityX, double gravityY,
            double gravityZ, double smoothingRadius, double gasConstant, double restDensity,
            double viscosity, double surfaceTension);
    public static native int fluidAddParticle(long world, int id, double x, double y, double z,
            double vx, double vy, double vz, double mass);
    public static native int fluidParticleCount(long world, int id);
    public static native boolean fluidStep(long world, int id, double deltaSeconds);

    // ── The pipeline read-back ──────────────────────────────────────────
    public static native boolean fluidGetPipelineStats(long world, int id, long out);
    public static native int fluidReadSoaScalar(long world, int id, int attribute, long out,
            int capacity);

    // ── Diagnostics: what this build runs on ────────────────────────────
    public static native int particlePipelineLaneWidth();
    public static native boolean particlePipelineSimdAvailable();

    // ── Tyndall: one per-channel light shaft through the cloud ──────────
    public static native int tyndallSourceAbiVersion();
    public static native boolean tyndallSpectralFromWorld(long world, int source, int id,
            double ox, double oy, double oz, double dx, double dy, double dz, double length,
            double smoothingRadius, double sigmaScaR, double sigmaScaG, double sigmaScaB,
            double sigmaExtR, double sigmaExtG, double sigmaExtB, double phase, double lightR,
            double lightG, double lightB, int steps, long outR, long outG, long outB);
}
