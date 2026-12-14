package org.polaris2023.mps;

/**
 * Standalone JNI smoke fixture for the soft-body pipeline; compile separately from the
 * application class.
 *
 * <p>The pipeline never runs on its own: it is the part of {@code worldStep} that gathers
 * a soft body into an SoA view, packs its edges, projects the strain limit and applies the
 * cancellation policy. This fixture drives one rope through every entry: the switches, the
 * per-step budget gate, the force registries, the SoA read-back and the GPU policy.
 *
 * <p>Struct outputs are native addresses passed as {@code long}, so the fixture allocates
 * them off-heap with {@link Arena} and reads the fields it asserts on. Offsets are the
 * {@code repr(C)} layout of the reports; only the leading fields are read, which keeps the
 * fixture stable as reports grow.
 */
public final class MPSNative {
    private MPSNative() {}

    public static native long worldCreate(double gravity_x, double gravity_y, double gravity_z);
    public static native void worldStep(long world, double dt);
    public static native void worldDestroy(long world);
    public static native int abiLastErrorCode();
    public static native long softBodyBuildRope(long world, double start_x, double start_y, double start_z, double end_x, double end_y, double end_z, int n, double particle_mass, double compliance, int iterations, int pin_start, int pin_end, int closed, int bending);
    public static native long softBodyParticleCount(long world, int id);
    /** Raw u32 edge count. Use Integer.toUnsignedLong and check abiLastErrorCode for errors. */
    public static native int softBodyScaleRestLength(long world, int id, double factor);
    // The pipeline switches. `1`/`0` are the Java spelling of the C `Bool`.
    public static native boolean softPipelineSetPushPop(long world, int enabled);
    public static native boolean softPipelineSetStrainLimit(long world, double limit, double omega, int iterations);
    public static native boolean softPipelineClearStrainLimit(long world);
    public static native boolean softPipelineSetCancel(long world, int mode, double rate_per_s, int kinds, double min_resistance, double blocked_speed, double residual, double max_cancel_per_step);
    public static native boolean softPipelineClearCancel(long world);
    public static native boolean softPipelineGetConfig(long world, long out);
    // The GPU policy: a per-world switch, a one-way latch and a process-wide latch.
    public static native boolean softPipelineSetGpuMode(long world, int mode);
    public static native int softPipelineGetGpuMode(long world);
    public static native boolean softPipelineSetGpuThreshold(long world, int min_edges);
    public static native boolean softPipelineDisableGpu(long world);
    public static native void softPipelineDisableGpuGlobally();
    public static native boolean softPipelineGpuGloballyDisabled();
    public static native boolean softPipelineApplyEnv(long world);
    // The process-wide GPU library. A host that ships it outside the loader search order passes
    // the path; an embedder that cannot hand out a real file passes the image. Loading is one-way.
    public static native boolean gpuAvailable();
    public static native boolean gpuRegisterLibrary(String path);
    public static native boolean gpuRegisterLibraryBytes(byte[] bytes, String name);
    public static native int gpuCopyBackendName(long buf, int capacity);
    // The per-step budget gate.
    public static native boolean softPipelineSetBudget(long world, int max_particles, int max_edges);
    public static native boolean softPipelineGetBudget(long world, long out);
    // Observation.
    public static native int softPipelineLaneWidth();
    public static native boolean softPipelineSimdAvailable();
    public static native boolean softPipelineGetStats(long world, long out);
    public static native boolean softPipelineGetBackend(long world, long out);
    public static native boolean softPipelineGetGpuDetails(long world, long out);
    public static native int softPipelineCopyGpuName(long world, long buf, int capacity);
    public static native int softPipelineCopyGpuDriver(long world, long buf, int capacity);
    public static native int softPipelineCopyCpuReason(long world, long buf, int capacity);
    public static native boolean softPipelineBodyRange(long world, int id, long out_first, long out_count);
    public static native int softPipelineReadSoaVector(long world, int attribute, long out_xyz, int capacity);
    public static native int softPipelineReadSoaScalar(long world, int attribute, long out, int capacity);
    public static native int softPipelineReadEdges(long world, long out_a, long out_b, long out_rest, int capacity);
    // The per-body persistent force registries.
    public static native long softPipelineForceAdd(long world, int id, int kind, int persistent, int first, int count, double fx, double fy, double fz);
    public static native long softPipelineForceAddBody(long world, int id, int kind, int persistent, double fx, double fy, double fz);
    public static native boolean softPipelineForceRemove(long world, int id, int kind, long entry);
    public static native boolean softPipelineForceClearKind(long world, int id, int kind);
    public static native boolean softPipelineForceClear(long world, int id);
    public static native int softPipelineForceCount(long world, int id);
    public static native boolean softPipelineForceTotal(long world, int id, long out);
    public static native boolean softPipelineForceEntry(long world, int id, int kind, int index, long out);
    public static native int softPipelineDrainTransient(long world);
    public static native int softPipelineRegistryCount(long world);
}
