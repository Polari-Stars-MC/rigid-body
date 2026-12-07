package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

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

    // Switches and codes, mirroring the C constants.
    private static final int GPU_MODE_AUTO = 0;
    private static final int GPU_MODE_OFF = 1;
    private static final int FORCE_THRUST = 1;
    private static final int SOA_POSITION = 0;
    private static final int SOA_MASS = 0;
    private static final int SOA_INV_MASS = 1;
    private static final int ERR_NULL_POINTER = 1;
    private static final int ERR_UNSUPPORTED = 5;

    private static final int ROPE_PARTICLES = 8;

    // Field offsets into the repr(C) reports (leading fields only).
    private static final long CONFIG_PUSH_POP = 0;
    private static final long CONFIG_HAS_STRAIN_LIMIT = 1;
    private static final long STATS_BODIES = 0;
    private static final long STATS_PARTICLES = 8;
    private static final long STATS_EDGES = 16;
    private static final long STATS_FORCED_PARTICLES = 24;
    private static final long BUDGET_PARTICLES = 16;
    private static final long BUDGET_EDGES = 24;
    private static final long BUDGET_GATED = 32;
    private static final long BUDGET_SKIPPED_STEPS = 40;
    private static final long FORCE_ENTRY_COUNT = 12;
    private static final long FORCE_ENTRY_PERSISTENT = 40;
    private static final long BACKEND_ON_GPU = 0;
    private static final long BACKEND_CPU_REASON = 4;
    private static final long BACKEND_HAS_DEVICE = 8;

    // Sizes of the repr(C) reports, i.e. what has to be allocated for one of them. The
    // outputs are opaque to this fixture, but an undersized buffer is a buffer overflow in
    // native code, so the sizes are named and checked against the Rust side.
    private static final long SIZE_STATS = 192;
    private static final long SIZE_CONFIG = 96;
    private static final long SIZE_BUDGET = 48;
    private static final long SIZE_FORCE_ENTRY = 48;
    private static final long SIZE_BACKEND = 12;
    private static final long SIZE_GPU_DETAILS = 28;

    /** Bytes of `count` `double` values. */
    private static long doubles(int count) {
        return 8L * count;
    }

    /** Bytes of `count` `int` values. */
    private static long ints(int count) {
        return 4L * count;
    }

    private static void check(boolean condition, String message) {
        if (!condition) throw new AssertionError(message);
    }

    private static long u8(MemorySegment segment, long offset) {
        return segment.get(ValueLayout.JAVA_BYTE, offset);
    }

    public static void main(String[] args) {
        System.load(args[0]);
        check(softPipelineLaneWidth() >= 1, "lane width must be at least one");
        try (Arena arena = Arena.ofConfined()) {
            long world = worldCreate(0, 0, 0);
            check(world != 0, "world creation failed");
            try {
                run(world, arena);
            } finally {
                worldDestroy(world);
            }
        }
        System.out.println("JNI soft pipeline smoke test passed");
    }

    private static void run(long world, Arena arena) {
        long rope = softBodyBuildRope(world, 0, 0, 0, 0, 3, 0, ROPE_PARTICLES, 1.0, 1.0e-6, 8, 1, 1, 0, 0);
        check(
            rope >= 0,
            "the rope build must report the id it created, got " + rope + ", error "
                + abiLastErrorCode()
        );
        int id = (int) rope;
        long particles = softBodyParticleCount(world, id);
        check(
            particles == ROPE_PARTICLES,
            "rope build failed: id " + id + " holds " + particles + " particles, error "
                + abiLastErrorCode()
        );

        // ── A null output pointer is a programming error, not a crash. ──
        MemorySegment stats = arena.allocate(SIZE_STATS);
        check(!softPipelineGetStats(world, 0), "a null statistics output must be refused");
        check(abiLastErrorCode() == ERR_NULL_POINTER, "null output must report the null pointer");

        // ── Switches round-trip through the configuration report. ──
        MemorySegment config = arena.allocate(SIZE_CONFIG);
        check(softPipelineSetPushPop(world, 1), "push/pop switch refused");
        check(softPipelineSetStrainLimit(world, 0.05, 1.0, 4), "strain limit refused");
        check(!softPipelineSetStrainLimit(world, -1.0, 1.0, 4), "a negative limit must be refused");
        check(softPipelineGetConfig(world, config.address()), "configuration report failed");
        check(u8(config, CONFIG_PUSH_POP) == 1, "push/pop must be reported");
        check(u8(config, CONFIG_HAS_STRAIN_LIMIT) == 1, "the strain limit must be reported");
        check(softPipelineClearStrainLimit(world), "clearing the strain limit failed");
        check(softPipelineGetConfig(world, config.address()), "configuration report failed");
        check(u8(config, CONFIG_HAS_STRAIN_LIMIT) == 0, "the cleared limit must be reported off");

        // ── The SoA view and the packed edges describe the rope. ──
        worldStep(world, 1.0 / 60.0);
        check(softPipelineGetStats(world, stats.address()), "statistics report failed");
        check(stats.get(ValueLayout.JAVA_LONG, STATS_BODIES) == 1, "body count mismatch");
        check(
            stats.get(ValueLayout.JAVA_LONG, STATS_PARTICLES) == ROPE_PARTICLES,
            "particle count mismatch"
        );
        long edges = stats.get(ValueLayout.JAVA_LONG, STATS_EDGES);
        check(edges == ROPE_PARTICLES - 1, "a rope without bending has n-1 edges, got " + edges);

        MemorySegment first = arena.allocate(ints(1));
        MemorySegment count = arena.allocate(ints(1));
        check(
            softPipelineBodyRange(world, (int) rope, first.address(), count.address()),
            "body range failed"
        );
        check(first.get(ValueLayout.JAVA_INT, 0) == 0, "the first body starts at index 0");
        check(
            count.get(ValueLayout.JAVA_INT, 0) == ROPE_PARTICLES,
            "body range count mismatch"
        );

        MemorySegment positions = arena.allocate(doubles(3 * ROPE_PARTICLES));
        check(
            softPipelineReadSoaVector(world, SOA_POSITION, positions.address(), ROPE_PARTICLES)
                == ROPE_PARTICLES,
            "the SoA view must be readable"
        );
        check(
            Math.abs(positions.getAtIndex(ValueLayout.JAVA_DOUBLE, 3 * 7 + 1) - 3.0) < 1.0e-6,
            "the last particle of the rope must end at y = 3"
        );
        MemorySegment edgeA = arena.allocate(ints(ROPE_PARTICLES));
        MemorySegment edgeB = arena.allocate(ints(ROPE_PARTICLES));
        MemorySegment edgeRest = arena.allocate(doubles(ROPE_PARTICLES));
        check(
            softPipelineReadEdges(world, edgeA.address(), edgeB.address(), edgeRest.address(), ROPE_PARTICLES)
                == ROPE_PARTICLES - 1,
            "the edge stream must be readable"
        );
        check(
            edgeB.getAtIndex(ValueLayout.JAVA_INT, 0) == 1,
            "the first edge of a rope must join particles 0 and 1"
        );

        // ── The budget gate turns the passes off for a step that is too big. ──
        // This runs before any registry exists: a body that holds one is still gathered by
        // the fork, because registry forces are not gated.
        MemorySegment budget = arena.allocate(SIZE_BUDGET);
        check(softPipelineSetBudget(world, 0, 0), "lifting every cap failed");
        check(softPipelineGetBudget(world, budget.address()), "budget report failed");
        check(u8(budget, BUDGET_GATED) == 0, "an uncapped world must not be gated");
        check(softPipelineSetBudget(world, ROPE_PARTICLES - 1, 0), "setting a cap failed");
        check(softPipelineGetBudget(world, budget.address()), "budget report failed");
        check(
            budget.get(ValueLayout.JAVA_LONG, BUDGET_PARTICLES) == ROPE_PARTICLES,
            "the cap must be measured against the live data"
        );
        check(
            budget.get(ValueLayout.JAVA_LONG, BUDGET_EDGES) == ROPE_PARTICLES - 1,
            "the edge count of the cap must be measured"
        );
        check(u8(budget, BUDGET_GATED) == 1, "the rope must be over the cap");
        worldStep(world, 1.0 / 60.0);
        check(softPipelineGetBudget(world, budget.address()), "budget report failed");
        check(
            budget.get(ValueLayout.JAVA_LONG, BUDGET_SKIPPED_STEPS) == 1,
            "the gated step must be counted"
        );
        check(softPipelineGetStats(world, stats.address()), "statistics report failed");
        check(
            stats.get(ValueLayout.JAVA_LONG, STATS_PARTICLES) == 0,
            "a gated step must not gather the SoA view"
        );
        check(softPipelineSetBudget(world, 0, 0), "lifting the cap failed");
        worldStep(world, 1.0 / 60.0);
        check(softPipelineGetStats(world, stats.address()), "statistics report failed");
        check(
            stats.get(ValueLayout.JAVA_LONG, STATS_PARTICLES) == ROPE_PARTICLES,
            "the passes must run again once the cap is lifted"
        );

        // ── Registry forces are applied, counted and taken back out. ──
        long entry = softPipelineForceAdd(world, (int) rope, FORCE_THRUST, 1, 0, ROPE_PARTICLES, 0, 1, 0);
        check(entry >= 0, "registry add failed with " + entry);
        check(softPipelineForceCount(world, (int) rope) == 1, "registry count mismatch");
        check(softPipelineRegistryCount(world) == 1, "registry table size mismatch");
        MemorySegment forceTotal = arena.allocate(doubles(3));
        check(
            softPipelineForceTotal(world, (int) rope, forceTotal.address()),
            "registry total failed"
        );
        check(
            Math.abs(forceTotal.getAtIndex(ValueLayout.JAVA_DOUBLE, 1) - ROPE_PARTICLES) < 1.0e-9,
            "the total force must be the per-particle force times the count"
        );
        MemorySegment forceEntry = arena.allocate(SIZE_FORCE_ENTRY);
        check(
            softPipelineForceEntry(world, (int) rope, FORCE_THRUST, 0, forceEntry.address()),
            "registry entry read failed"
        );
        check(forceEntry.get(ValueLayout.JAVA_INT, FORCE_ENTRY_COUNT) == ROPE_PARTICLES, "entry count mismatch");
        check(u8(forceEntry, FORCE_ENTRY_PERSISTENT) == 1, "entry persistence mismatch");

        worldStep(world, 1.0 / 60.0);
        check(softPipelineGetStats(world, stats.address()), "statistics report failed");
        check(
            stats.get(ValueLayout.JAVA_LONG, STATS_FORCED_PARTICLES) == ROPE_PARTICLES,
            "the registry must have applied its force to every particle"
        );
        // The scalar columns: a pinned particle carries the free-particle mass but no
        // inverse mass, which is what makes it an anchor.
        MemorySegment mass = arena.allocate(doubles(ROPE_PARTICLES));
        check(
            softPipelineReadSoaScalar(world, SOA_MASS, mass.address(), ROPE_PARTICLES)
                == ROPE_PARTICLES,
            "the mass column must be readable"
        );
        check(Math.abs(mass.getAtIndex(ValueLayout.JAVA_DOUBLE, 0) - 1.0) < 1.0e-9, "mass mismatch");
        MemorySegment invMass = arena.allocate(doubles(ROPE_PARTICLES));
        check(
            softPipelineReadSoaScalar(world, SOA_INV_MASS, invMass.address(), ROPE_PARTICLES)
                == ROPE_PARTICLES,
            "the inverse mass column must be readable"
        );
        check(
            invMass.getAtIndex(ValueLayout.JAVA_DOUBLE, 0) == 0.0,
            "a pinned end must have no inverse mass"
        );

        check(
            softPipelineForceRemove(world, (int) rope, FORCE_THRUST, entry),
            "registry removal failed"
        );
        check(softPipelineForceCount(world, (int) rope) == 0, "the registry must be empty");

        // A transient entry is dropped by the explicit drain, and only by it.
        check(
            softPipelineForceAddBody(world, (int) rope, FORCE_THRUST, 0, 0, 2, 0) >= 0,
            "transient add failed"
        );
        worldStep(world, 1.0 / 60.0);
        check(softPipelineForceCount(world, (int) rope) == 1, "a transient entry must survive a step");
        check(softPipelineDrainTransient(world) == 1, "the drain must report the entry it removed");
        check(softPipelineForceCount(world, (int) rope) == 0, "the drain must empty the registry");
        check(softPipelineForceClear(world, (int) rope), "clearing the registry failed");

        // ── GPU policy: off unless asked for, and nothing is reported without a device. ──
        check(
            softPipelineGetGpuMode(world) == GPU_MODE_OFF,
            "the default policy must be off, got " + softPipelineGetGpuMode(world)
        );
        check(softPipelineSetGpuThreshold(world, 16), "the device threshold must be settable");
        check(softPipelineApplyEnv(world), "applying the environment must succeed");
        // With neither RAPIER_SOFT_GPU nor RAPIER_GPU set, the environment must not
        // override the policy the host configured, and this build defaults to the CPU.
        check(
            softPipelineGetGpuMode(world) == GPU_MODE_OFF,
            "a silent environment must keep the configured policy"
        );
        MemorySegment backend = arena.allocate(SIZE_BACKEND);
        check(softPipelineGetBackend(world, backend.address()), "backend report failed");
        check(u8(backend, BACKEND_ON_GPU) == 0, "no step projected on a device here");
        check(
            softPipelineCopyCpuReason(world, 0, 0) >= 1,
            "the CPU reason must at least be the empty string"
        );
        // A world that never projected on a device reports no device identity, so the
        // details entry refuses rather than inventing one, and the backend report agrees.
        MemorySegment details = arena.allocate(SIZE_GPU_DETAILS);
        boolean hasDevice = softPipelineGetGpuDetails(world, details.address());
        check(
            u8(backend, BACKEND_HAS_DEVICE) == (hasDevice ? 1 : 0),
            "the backend report and the details entry must agree on the device"
        );
        int nameBytes = softPipelineCopyGpuName(world, 0, 0);
        if (hasDevice) {
            check(nameBytes > 1, "a device must have a name, got " + nameBytes + " bytes");
            check(softPipelineCopyGpuDriver(world, 0, 0) > 1, "a device must have a driver");
        } else {
            check(nameBytes == 0, "without a device the name copy must report no bytes");
            check(
                abiLastErrorCode() == ERR_UNSUPPORTED,
                "without a device the name copy must report the missing device"
            );
        }
        // The world latch is one-way: after it, the automatic policy is refused.
        check(softPipelineDisableGpu(world), "the world latch failed");
        check(softPipelineGetGpuMode(world) == GPU_MODE_OFF, "the latch must leave the policy off");
        check(!softPipelineSetGpuMode(world, GPU_MODE_AUTO), "the latch must refuse the automatic policy");
    }
}
