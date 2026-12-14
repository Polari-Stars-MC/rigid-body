package org.polaris2023.mps;

import static org.polaris2023.mps.MPSNative.*;

/**
 * The smallest runnable MPS host: load the native library, build one world, drop a
 * cube onto fixed ground, read the body back, and destroy the world.
 *
 * <p>No Maven or Gradle is involved; two commands from the repository root are the
 * whole build:
 *
 * <pre>{@code
 * javac -d out crates/mps-test/java/quickstart/org/polaris2023/mps/MPSNative.java \
 *                 crates/mps-test/java/quickstart/org/polaris2023/mps/Quickstart.java
 * java --enable-preview -cp out org.polaris2023.mps.Quickstart --native "<path to mps.dll>"
 * }</pre>
 *
 * <p>The model is deliberately plain: {@code System.load} plus the declared natives
 * from {@link MPSNative}. No FFI linkage, no symbol lookup and no native-memory
 * helper is needed - the read-back entry returns a fresh {@code double[]} - so the
 * example compiles with a plain {@code javac} and runs on JDK 21 and on JDK 17
 * alike: nothing here is a preview API.
 */
public final class Quickstart {
    /** {@code BodyStatus} tags, as decoded by the C ABI. */
    private static final int DYNAMIC = 0;
    private static final int FIXED = 1;

    /** {@code ShapeType_Cuboid}; the three shape values are half extents. */
    private static final int CUBOID = 1;

    /**
     * {@code ERR_INVALID_ARGUMENT}: the code a refused argument leaves in the error
     * slot, for example a step with a zero or NaN delta.
     */
    private static final int ERR_INVALID_ARGUMENT = 2;

    private static final double STEP_SECONDS = 1.0 / 60.0;
    private static final int STEP_COUNT = 60;

    /** Ground: a wide, 1 m thick slab whose top face is the plane y = 0. */
    private static final double GROUND_HALF_HEIGHT = 0.5;
    private static final double GROUND_HALF_SPAN = 10.0;

    /** Cube: 1 m per side, released 2 m above the ground plane. */
    private static final double CUBE_HALF_EXTENT = 0.5;
    private static final double CUBE_START_Y = 2.0;

    /** The ground's top face is y = 0, so the cube's centre settles at half an extent. */
    private static final double REST_Y_MIN = 0.45;
    private static final double REST_Y_MAX = 0.55;

    private static final String USAGE =
            "usage: java --enable-preview -cp out org.polaris2023.mps.Quickstart --native <absolute path to mps.dll>";

    private Quickstart() {}

    public static void main(String[] args) {
        String library = nativeLibraryArgument(args);
        if (library == null) {
            System.err.println(USAGE);
            System.exit(2);
            return;
        }

        System.load(library);
        System.out.println("native library: " + library);
        // The ABI version is the only version the C surface publishes; compare it
        // against mps-ffm::ABI_VERSION before trusting any other entry point.
        System.out.println("mps ABI version: " + abiVersion());
        if (checkModeLibraries(args)) {
            check(modeAvailable(1), "the packaged mps-arena mode library was not loadable");
            check(modeAvailable(2), "the packaged mps-unsafe mode library was not loadable");
        }

        long world = worldCreate(0.0, -9.81, 0.0);
        check(world > 0, "worldCreate failed: " + abiLastErrorCode());

        try {
            long ground = insertCuboidBody(world, FIXED, 0.0, -GROUND_HALF_HEIGHT, 0.0,
                    GROUND_HALF_SPAN, GROUND_HALF_HEIGHT, GROUND_HALF_SPAN);
            long cube = insertCuboidBody(world, DYNAMIC, 0.0, CUBE_START_Y, 0.0,
                    CUBE_HALF_EXTENT, CUBE_HALF_EXTENT, CUBE_HALF_EXTENT);
            check(ground > 0, "the ground body was not created");
            check(cube > 0, "the cube body was not created");

            // An error path costs one call: worldStep returns void, so a rejected dt
            // is only visible in the error slot. The slot is cleared afterwards so
            // the loop below cannot read this code as its own failure.
            worldStep(world, 0.0);
            check(abiLastErrorCode() == ERR_INVALID_ARGUMENT,
                    "a zero dt must be refused with ERR_INVALID_ARGUMENT, got " + abiLastErrorCode());
            abiClearLastError();

            double initial = translationY(world, cube);
            check(initial == CUBE_START_Y, "unexpected cube height after rejected step: " + initial);
            System.out.printf("cube y before stepping: %.4f m%n", initial);

            for (int step = 0; step < STEP_COUNT; step++) {
                worldStep(world, STEP_SECONDS);
                int code = abiLastErrorCode();
                check(code == 0, "worldStep " + step + " was refused with error " + code);
                if (step + 1 == STEP_COUNT / 2) {
                    double falling = translationY(world, cube);
                    check(falling > REST_Y_MAX && falling < initial, "expected free fall: y = " + falling);
                }
            }

            double resting = translationY(world, cube);
            System.out.printf("cube y after %d steps of %.6f s: %.4f m%n",
                    STEP_COUNT, STEP_SECONDS, resting);
            check(translationY(world, ground) == -GROUND_HALF_HEIGHT, "fixed ground moved");
            check(resting >= REST_Y_MIN && resting <= REST_Y_MAX,
                    "the cube did not settle on the ground: y = " + resting);
        } finally {
            worldDestroy(world);
        }

        // The handle is dead now. A second destroy is refused instead of freeing
        // the allocation twice; because worldDestroy is void, the error slot is the
        // only evidence. A stale handle is refused with ERR_INVALID_ARGUMENT (2),
        // matching the C header and the Rust test: the JNI layer rejects the dead
        // handle before the C entry runs, and a raw C host passing the dead pointer
        // directly reaches the same code through the registry check.
        abiClearLastError();
        worldDestroy(world);
        int code = abiLastErrorCode();
        check(code == ERR_INVALID_ARGUMENT,
                "a second worldDestroy must be refused with ERR_INVALID_ARGUMENT ("
                        + ERR_INVALID_ARGUMENT + "), got " + code);
        System.out.println("second worldDestroy rejected with ERR_INVALID_ARGUMENT (" + code + ")");

        System.out.println("quickstart ok");
    }

    /**
     * Reads {@code --native <absolute path>} and returns the path, or {@code null}
     * when the flag is absent. The value is taken verbatim, so a path containing
     * spaces works as long as the shell keeps it one argument.
     */
    private static String nativeLibraryArgument(String[] args) {
        for (int i = 0; i + 1 < args.length; i++) {
            if (args[i].equals("--native")) {
                return args[i + 1];
            }
        }
        return null;
    }

    /** Enables the optional-library check used when validating an assembled SDK package. */
    private static boolean checkModeLibraries(String[] args) {
        for (String arg : args) {
            if (arg.equals("--check-modes")) {
                return true;
            }
        }
        return false;
    }

    /**
     * Creates a body at {@code (x, y, z)} with one cuboid collider attached, both
     * through their builders: {@code rigidBodyBuilderBuild} and
     * {@code colliderBuilderBuild} consume their builder, and the insert consumes
     * the build, so nothing here is leaked or destroyed twice.
     *
     * <p>A failed builder or insert answers {@code -1}, not {@code 0} (the Java
     * surface translates the C null to {@code -1} so the sentinel cannot collide
     * with a valid handle), which is why every check here is {@code > 0}. The
     * collider has to be inserted <em>with</em> the body as its parent: a collider
     * inserted on its own is not attached to any body, and the body then has no
     * shape to collide with.
     */
    private static long insertCuboidBody(long world, int status, double x, double y, double z,
            double halfX, double halfY, double halfZ) {
        long builder = rigidBodyBuilderCreate(status);
        check(builder > 0, "rigidBodyBuilderCreate failed: " + abiLastErrorCode());
        rigidBodyBuilderSetTranslation(builder, x, y, z);
        long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
        check(body > 0, "worldInsertRigidBody failed: " + abiLastErrorCode());

        long collider = colliderBuilderBuild(colliderBuilderCreate(CUBOID, halfX, halfY, halfZ));
        check(collider > 0, "colliderBuilderBuild failed: " + abiLastErrorCode());
        check(worldInsertColliderWithParent(world, collider, body) > 0,
                "worldInsertColliderWithParent failed: " + abiLastErrorCode());
        return body;
    }

    /**
     * Reads one body's translation and returns its y.
     *
     * <p>{@code rigidBodyGetTranslation} answers a fresh {@code [x, y, z]} array, so
     * the quickstart needs no native scratch buffer. A host that reads poses every
     * frame should use the out-parameter entry
     * ({@code rigidBodyGetTranslationOut}) or the shared-memory arena instead:
     * those write into memory the host already owns and allocate nothing per call.
     */
    private static double translationY(long world, long body) {
        double[] translation = rigidBodyGetTranslation(world, body);
        check(translation != null && translation.length == 3,
                "rigidBodyGetTranslation failed: " + abiLastErrorCode());
        check(abiLastErrorCode() == 0, "rigidBodyGetTranslation failed: " + abiLastErrorCode());
        return translation[1];
    }

    private static void check(boolean condition, String message) {
        if (!condition) {
            throw new AssertionError(message);
        }
    }
}
