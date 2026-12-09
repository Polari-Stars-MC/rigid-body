package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

/**
 * Program half of the fluid-pipeline JNI smoke fixture: one small SPH cloud
 * through the particle pipeline, its statistics, and one spectral light shaft.
 */
public final class MPSTest {
    /** Tyndall source selector: {@code 0} is a fluid (the ABI version is proved too). */
    private static final int SOURCE_FLUID = 0;
    /** SoA attribute selector: SPH density (a scalar column). */
    private static final int SOA_DENSITY = 4;
    /** Tyndall source ABI version this fixture speaks. */
    private static final int SOURCE_ABI_VERSION = 2;

    /** Backend ids of {@code FluidPipelineStats::backend}. */
    private static final int BACKEND_CPU_SCALAR = 0;
    private static final int BACKEND_CPU_SIMD = 1;
    private static final int BACKEND_CPU_PARALLEL = 2;
    private static final int BACKEND_GPU = 3;
    private static final int ERR_NULL_POINTER = 1;

    // Field offsets into the repr(C) statistics report, and the report size.
    private static final long STATS_PARTICLES = 0;
    private static final long STATS_PAIRS = 8;
    private static final long STATS_STACK_PUSHES = 16;
    private static final long STATS_STACK_POPS = 24;
    private static final long STATS_STACK_OVERFLOWS = 32;
    private static final long STATS_CELLS = 40;
    private static final long STATS_WORK_ITEMS = 48;
    private static final long STATS_LANES = 56;
    private static final long STATS_KERNEL_INVOCATIONS = 64;
    private static final long STATS_BACKEND = 72;
    private static final long STATS_GPU = 76;
    private static final long SIZE_STATS = 80;

    // A small cloud: a 40 x 3 x 3 block of fluid at 0.4 m spacing, not the DustLab
    // scale. It is deliberately long and thin along +x so the spectral line of sight
    // below runs through 16 m of it instead of clipping the edge.
    private static final int LENGTH_PARTICLES = 40;
    private static final int CROSS_PARTICLES = 3;
    private static final int PARTICLES = LENGTH_PARTICLES * CROSS_PARTICLES * CROSS_PARTICLES;
    private static final double SPACING = 0.4;
    private static final double SMOOTHING_RADIUS = 0.8;
    private static final double PARTICLE_MASS = 1.0e-3;
    private static final double DT = 1.0 / 60.0;
    /** Documented at-rest density of the SPH fluid. */
    private static final double REST_DENSITY = 1000.0;
    /** Cross-section of the block the line of sight runs down, in metres. */
    private static final double BLOCK_WIDTH = (CROSS_PARTICLES - 1) * SPACING;
    /** Mid-row offset, so the ray runs through the solid part of the block. */
    private static final double RAY_Y = 0.5 * BLOCK_WIDTH;

    // One line of sight down the block, and per-channel optics with a scattering
    // cross-section falling and an extinction cross-section rising with wavelength:
    // red is scattered most and absorbed least, so it must come out on top. The path
    // runs the whole 16 m of the cloud, which puts the shaft in the saturated regime
    // where the extinction difference - not the amplitude difference - decides the
    // order; over a short path the answer flips and blue would win.
    private static final int SPECTRAL_STEPS = 128;
    private static final double RAY_LENGTH = LENGTH_PARTICLES * SPACING + 1.0;
    private static final double SIGMA_SCA_R = 8.46e-3;
    private static final double SIGMA_SCA_G = 1.0e-2;
    private static final double SIGMA_SCA_B = 1.22e-2;
    private static final double SIGMA_EXT_R = 2.36e-2;
    private static final double SIGMA_EXT_G = 3.3e-2;
    private static final double SIGMA_EXT_B = 7.91e-2;
    private static final double PHASE = 1.0;
    private static final double LIGHT = 1.0;

    private static void check(boolean condition, String message) {
        if (!condition) throw new AssertionError(message);
    }

    private static long u8(MemorySegment segment, long offset) {
        return segment.get(ValueLayout.JAVA_BYTE, offset);
    }

    private static boolean finiteNonNegative(double value) {
        return Double.isFinite(value) && value >= 0.0;
    }

    public static void main(String[] args) {
        System.load(args[0]);
        // The lane width this build was compiled with: 4 or 8 for the vectorised
        // kernels, 1 when the target vectorises nothing.
        int laneWidth = particlePipelineLaneWidth();
        check(laneWidth == 1 || laneWidth == 4 || laneWidth == 8,
                "the documented lane widths are 1, 4 and 8, got " + laneWidth);
        check(particlePipelineSimdAvailable() || laneWidth == 1,
                "a build without the SIMD kernels must report one lane, got " + laneWidth);
        check(tyndallSourceAbiVersion() == SOURCE_ABI_VERSION,
                "tyndall source ids must be ABI version " + SOURCE_ABI_VERSION + ", got "
                        + tyndallSourceAbiVersion());
        try (Arena arena = Arena.ofConfined()) {
            long world = worldCreate(0, 0, 0);
            check(world != 0, "world creation failed, error " + abiLastErrorCode());
            try {
                run(world, arena);
            } finally {
                worldDestroy(world);
            }
        }
        System.out.println("JNI fluid pipeline smoke test passed");
    }

    private static void run(long world, Arena arena) {
        // ── The pipeline and a cloud ────────────────────────────────────
        int id = fluidCreate(world, 0, 0, 0, SMOOTHING_RADIUS, 2000.0, REST_DENSITY, 0.1, 0.0);
        check(id >= 0, "fluid create failed with " + id + ", error " + abiLastErrorCode());
        for (int x = 0; x < LENGTH_PARTICLES; x++) {
            for (int y = 0; y < CROSS_PARTICLES; y++) {
                for (int z = 0; z < CROSS_PARTICLES; z++) {
                    int index = fluidAddParticle(world, id, x * SPACING, y * SPACING, z * SPACING,
                            0, 0, 0, PARTICLE_MASS);
                    check(index >= 0, "particle add failed with " + index + ", error "
                            + abiLastErrorCode());
                }
            }
        }
        int count = fluidParticleCount(world, id);
        check(count == PARTICLES, "the cloud must hold " + PARTICLES + " particles, got " + count);

        // A null statistics output is a programming error, not a crash.
        MemorySegment stats = arena.allocate(SIZE_STATS);
        check(!fluidGetPipelineStats(world, id, 0), "a null statistics output must be refused");
        check(abiLastErrorCode() == ERR_NULL_POINTER,
                "a null output must report the null pointer, got " + abiLastErrorCode());

        // ── One step of the pipeline ────────────────────────────────────
        check(fluidStep(world, id, DT), "the step must succeed, error " + abiLastErrorCode());

        check(fluidGetPipelineStats(world, id, stats.address()), "statistics read failed");
        check(stats.get(ValueLayout.JAVA_LONG, STATS_PARTICLES) == PARTICLES,
                "every particle must be simulated, got "
                        + stats.get(ValueLayout.JAVA_LONG, STATS_PARTICLES));
        long pairs = stats.get(ValueLayout.JAVA_LONG, STATS_PAIRS);
        check(pairs > 0, "a lattice at " + SPACING + " m with a " + SMOOTHING_RADIUS
                + " m radius must have neighbour pairs, got " + pairs);
        check(stats.get(ValueLayout.JAVA_LONG, STATS_STACK_PUSHES) > 0,
                "the pair stage must push work, got "
                        + stats.get(ValueLayout.JAVA_LONG, STATS_STACK_PUSHES));
        check(stats.get(ValueLayout.JAVA_LONG, STATS_STACK_POPS) > 0,
                "the pair stage must pop work, got "
                        + stats.get(ValueLayout.JAVA_LONG, STATS_STACK_POPS));
        check(stats.get(ValueLayout.JAVA_LONG, STATS_STACK_OVERFLOWS) == 0,
                "the current fork never spills the stack, got "
                        + stats.get(ValueLayout.JAVA_LONG, STATS_STACK_OVERFLOWS));
        check(stats.get(ValueLayout.JAVA_LONG, STATS_CELLS) > 0,
                "a cloud must occupy grid cells, got "
                        + stats.get(ValueLayout.JAVA_LONG, STATS_CELLS));
        check(stats.get(ValueLayout.JAVA_LONG, STATS_WORK_ITEMS) > 0,
                "the parallel queue must get work, got "
                        + stats.get(ValueLayout.JAVA_LONG, STATS_WORK_ITEMS));
        check(stats.get(ValueLayout.JAVA_LONG, STATS_LANES) >= 1,
                "at least one lane must be reported, got "
                        + stats.get(ValueLayout.JAVA_LONG, STATS_LANES));
        // One kernel call per pair is the documented invariant, not a coincidence.
        check(stats.get(ValueLayout.JAVA_LONG, STATS_KERNEL_INVOCATIONS) == pairs,
                "kernel invocations must equal the pair count, got "
                        + stats.get(ValueLayout.JAVA_LONG, STATS_KERNEL_INVOCATIONS) + " for "
                        + pairs + " pairs");
        int backend = stats.get(ValueLayout.JAVA_INT, STATS_BACKEND);
        check(backend >= BACKEND_CPU_SCALAR && backend <= BACKEND_GPU,
                "the backend must be a documented id, got " + backend);
        check(u8(stats, STATS_GPU) == 0,
                "this cloud is far below the device threshold, so the step must be on the cpu");
        check(backend != BACKEND_GPU, "a cpu step must not report the gpu backend");

        // The density column the force kernels produced: positive and finite
        // everywhere, because every particle of the lattice has neighbours.
        MemorySegment density = arena.allocate(8L * PARTICLES, 8);
        check(fluidReadSoaScalar(world, id, SOA_DENSITY, density.address(), PARTICLES)
                        == PARTICLES,
                "the density column must be readable, error " + abiLastErrorCode());
        for (int index = 0; index < PARTICLES; index++) {
            double value = density.getAtIndex(ValueLayout.JAVA_DOUBLE, index);
            check(finiteNonNegative(value) && value > 0.0,
                    "particle " + index + " must carry a positive finite density, got " + value);
        }
        double cornerDensity = density.getAtIndex(ValueLayout.JAVA_DOUBLE, 0);
        int centreIndex = (PARTICLES - 1) / 2;
        double centreDensity = density.getAtIndex(ValueLayout.JAVA_DOUBLE, centreIndex);
        // The density counts neighbours, so the middle of the cloud must be denser than
        // the corner that only has the seven neighbours of one octant.
        check(centreDensity > cornerDensity,
                "the cloud centre must be denser than a corner, got " + centreDensity + " vs "
                        + cornerDensity);

        // ── One spectral (Tyndall) scan through the same particles ──────
        MemorySegment red = arena.allocate(8, 8);
        MemorySegment green = arena.allocate(8, 8);
        MemorySegment blue = arena.allocate(8, 8);
        check(tyndallSpectralFromWorld(world, SOURCE_FLUID, id,
                -0.5, RAY_Y, RAY_Y, 1, 0, 0, RAY_LENGTH, SMOOTHING_RADIUS,
                SIGMA_SCA_R, SIGMA_SCA_G, SIGMA_SCA_B,
                SIGMA_EXT_R, SIGMA_EXT_G, SIGMA_EXT_B,
                PHASE, LIGHT, LIGHT, LIGHT, SPECTRAL_STEPS,
                red.address(), green.address(), blue.address()),
                "the spectral scan must succeed, error " + abiLastErrorCode());

        double r = red.get(ValueLayout.JAVA_DOUBLE, 0);
        double g = green.get(ValueLayout.JAVA_DOUBLE, 0);
        double b = blue.get(ValueLayout.JAVA_DOUBLE, 0);
        System.out.println("spectral r/g/b = " + String.format(java.util.Locale.ROOT, "%.9e %.9e %.9e", r, g, b));
        check(Double.isFinite(r) && Double.isFinite(g) && Double.isFinite(b),
                "every channel must be finite, got " + r + "/" + g + "/" + b);
        check(r > 0.0 && g > 0.0 && b > 0.0,
                "the line of sight crosses the cloud, so every channel must carry radiance, got "
                        + r + "/" + g + "/" + b);
        // Upper bound: radiance is the path integral of
        // `sigma_sca * phase * light * number_density * transmittance`, and the sampled
        // number density of a lattice is far above 1 per cubic metre, so the bound is the
        // unattenuated integral scaled by a generous density factor. Bounding it at all
        // is what catches a runaway accumulation; the exact factor is not pinned.
        double ceiling = SIGMA_SCA_B * PHASE * LIGHT * RAY_LENGTH * 1.0e3;
        check(r <= ceiling && g <= ceiling && b <= ceiling,
                "no channel may exceed " + ceiling + ", got " + r + "/" + g + "/" + b);
        // Extinction rises and scattering falls with wavelength, so the channels must
        // come out ordered red > green > blue: that is the "reddening" the model exists
        // for, and over this path length the extinction difference decides it.
        check(r > g, "red must out-scatter green, got " + r + " vs " + g);
        check(g > b, "green must out-scatter blue, got " + g + " vs " + b);
    }
}
