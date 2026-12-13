package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;

import static java.lang.foreign.ValueLayout.JAVA_DOUBLE;
import static org.polaris2023.mps.MPSNative.*;

/** Program half of the cosmos-floating-origin JNI smoke fixture: auto-recenter and manual recenter. */
public final class MPSTest {
    // Status codes (identical to the ERR_* / COSMOS_FRAME_* values in cosmos.h).
    private static final int ERR_NULL_POINTER = 1;
    private static final int ERR_INVALID_ARGUMENT = 2;
    private static final int FRAME_UNKNOWN_FRAME = 1001;
    private static final int FRAME_LEVEL_OUT_OF_ORDER = 1009;
    // Ranks in the eight-level chain (COSMOS_LEVEL_*); the finest two are the ones the
    // satellite constructor talks about.
    private static final int LEVEL_GALAXY = 2;
    private static final int LEVEL_PLANET = 6;
    private static final int LEVEL_SATELLITE = 7;

    private static void check(boolean condition, String message) {
        if (!condition) throw new AssertionError(message);
    }

    /** 读第 {@code index} 个 f64 槽（blob 按 8 字节一个 double 布局）。 */
    private static double slot(MemorySegment segment, long index) {
        return segment.get(JAVA_DOUBLE, 8L * index);
    }

    /**
     * Attach the fixture airframe with the given main-rotor radius and station count: two
     * two-blade 5.4 m rotors (0.20 m chord, 0.05 m hinge offset, thin-airfoil lift slope,
     * {@code Cd0} 0.012, {@code k} 0.05), 40 rad/s, 0.5 m^2 flat plate, 5 m boom, 0.01 s step,
     * 1.225 kg/m^3 and 9.81 m/s^2. The tail rotor keeps the fixture radius so only the main
     * rotor - the one the thin-disc inertia estimate is built from - changes.
     */
    private static int attach(long world, long body, double mainRadius, int stations) {
        return cosmosFlightControllerCreate(world, body,
                mainRadius, 2, 0.20, 0.05, 2.0 * Math.PI, 0.0, 0.012, 0.05,
                5.4, 2, 0.20, 0.05, 2.0 * Math.PI, 0.0, 0.012, 0.05,
                40.0, 0.5, 5.0, 1.0e-2, stations, 1.225, 9.81);
    }

    /** Relative comparison for the thin-disc estimate, whose radius is not exactly representable. */
    private static boolean closeTo(double actual, double expected) {
        return Math.abs(actual - expected) <= 1.0e-12 * Math.max(1.0, Math.abs(expected));
    }

    public static void main(String[] args) {
        System.load(args[0]);
        long world = cosmosWorldCreate(1.0, 4, 0, 0, 1, 0.0);
        check(world != 0, "cosmos world creation failed");
        try (Arena arena = Arena.ofConfined()) {
            MemorySegment offset = arena.allocate(8 * 3, 8);
            MemorySegment translation = arena.allocate(8 * 3, 8);

            long builder = cosmosSatelliteBuilder(1000.0, 5.0e6, 0, 0, 0, 0, 0, 0.1);
            check(builder != 0, "builder failed");
            long ship = cosmosWorldInsertBody(world, builder);
            check(ship != 0, "body insert failed");

            // 位置读回（sanity）
            check(cosmosBodyTranslationOut(world, ship, translation.address()) == 1, "translation read");
            check(slot(translation, 0) == 5.0e6, "initial x");

            // auto-recenter：threshold 1e7 > 距离 5e6 → 不触发。
            check(cosmosWorldAutoRecenter(world, ship, 1.0e7, offset.address()) == 0, "below threshold must not fire");
            // threshold 4e6 ≤ 距离 5e6 → 触发，offset = (-5e6, 0, 0)。
            check(cosmosWorldAutoRecenter(world, ship, 4.0e6, offset.address()) == 1, "above threshold must fire");
            check(slot(offset, 0) == -5.0e6 && slot(offset, 1) == 0.0 && slot(offset, 2) == 0.0,
                    "offset = -pivot");
            check(cosmosBodyTranslationOut(world, ship, translation.address()) == 1, "post-recenter read");
            check(slot(translation, 0) == 0.0, "pivot at origin");

            // 非法 threshold：不触发（0 返回），世界不动。
            check(cosmosWorldAutoRecenter(world, ship, 0.0, offset.address()) == 0, "zero threshold rejected");

            // 手动 recenter 仍可用：以任意点重定位。
            check(cosmosWorldRecenter(world, 10.0, 0, 0, offset.address()) == 1, "manual recenter");
            check(slot(offset, 0) == -10.0, "manual offset");

            // ── Flight controller lifecycle + principal inertia ──────────
            // The controller is the object the trim solver divides the body-frame moment by, and
            // the published `CosmosFlightConfig` is only reachable by pointer on the C side, so
            // this is the Java half that used to be missing: before
            // `cosmosFlightControllerCreate` existed a Java host could not attach a controller at
            // all and could only observe the "no controller" failures.
            MemorySegment inertia = arena.allocate(8 * 3, 8);

            check(attach(world, ship, 5.4, 8) == 0,
                    "a valid configuration must attach a flight controller");
            check(cosmosFlightControllerExists(world, ship),
                    "the body must now have a controller");

            // The override the trim solver consumes must survive the round trip bit for bit.
            check(cosmosFlightSetPrincipalInertia(world, ship, 4.0e5, 4.0e5, 8.0e5) == 0,
                    "a controller must accept a positive principal tensor");
            check(cosmosFlightPrincipalInertiaOut(world, ship, inertia.address()) == 3,
                    "the inertia in effect must be readable");
            check(slot(inertia, 0) == 4.0e5 && slot(inertia, 1) == 4.0e5 && slot(inertia, 2) == 8.0e5,
                    "the read-back must be the stored override");

            // A null out-buffer is a caller bug, not a successful fill.
            inertia.set(JAVA_DOUBLE, 0, -1.0);
            check(cosmosFlightPrincipalInertiaOut(world, ship, 0) == 0,
                    "a null output buffer is ERR_NULL_POINTER, not a fill");
            check(slot(inertia, 0) == -1.0, "a refused read must not write the buffer");

            // Clearing returns the solver to the thin-disc estimate m*R^2/4 (transverse) and
            // m*R^2/2 (axial) built from the body mass and the configured main-rotor radius.
            check(cosmosFlightClearPrincipalInertia(world, ship) == 0,
                    "clearing an existing override is not an error");
            check(cosmosFlightPrincipalInertiaOut(world, ship, inertia.address()) == 3,
                    "the estimate must be readable after the override is gone");
            double radiusSquared = 5.4 * 5.4;
            check(closeTo(slot(inertia, 0), 1000.0 * radiusSquared / 4.0)
                            && closeTo(slot(inertia, 1), 1000.0 * radiusSquared / 4.0)
                            && closeTo(slot(inertia, 2), 1000.0 * radiusSquared / 2.0),
                    "the read-back after clearing must be the thin-disc estimate");

            // A second create REPLACES the controller (the C entry's documented contract), and a
            // replacement starts with no override: the 2 m rotor's estimate is exactly 1000/2000,
            // so the change is observable in the read-back.
            check(attach(world, ship, 2.0, 8) == 0,
                    "a second create must replace the controller, not be refused");
            check(cosmosFlightControllerExists(world, ship),
                    "a replacement keeps the body flown");
            check(cosmosFlightPrincipalInertiaOut(world, ship, inertia.address()) == 3,
                    "the replacement's estimate must be readable");
            check(slot(inertia, 0) == 1000.0 && slot(inertia, 1) == 1000.0
                            && slot(inertia, 2) == 2000.0,
                    "a replacement must start without the previous override");

            // A refused configuration stores nothing: the controller above is untouched.
            check(attach(world, ship, 5.4, 1) == 2,
                    "stations = 1 is ERR_INVALID_ARGUMENT");
            check(cosmosFlightPrincipalInertiaOut(world, ship, inertia.address()) == 3
                            && slot(inertia, 0) == 1000.0,
                    "a refused create must not replace the live controller");

            // An unknown body is ERR_NOT_FOUND, and no controller can exist for it.
            check(attach(world, 0, 5.4, 8) == 3, "an unknown body is ERR_NOT_FOUND");
            check(!cosmosFlightControllerExists(world, 0), "an unknown body has no controller");
            check(cosmosFlightControllerCreate(0, ship,
                            5.4, 2, 0.20, 0.05, 2.0 * Math.PI, 0.0, 0.012, 0.05,
                            5.4, 2, 0.20, 0.05, 2.0 * Math.PI, 0.0, 0.012, 0.05,
                            40.0, 0.5, 5.0, 1.0e-2, 8, 1.225, 9.81) == 1,
                    "a null world is ERR_NULL_POINTER");

            // Dispose, then the historical error paths: destroy is not idempotent.
            check(cosmosFlightControllerDestroy(world, ship) == 0,
                    "destroying an attached controller must succeed");
            check(!cosmosFlightControllerExists(world, ship), "the controller must be gone");
            check(cosmosFlightControllerDestroy(world, ship) == 3,
                    "a second destroy is ERR_NOT_FOUND");
            check(cosmosFlightSetPrincipalInertia(world, ship, 4.0e5, 4.0e5, 8.0e5) == 3,
                    "storing a principal inertia needs a flight controller");
            check(cosmosFlightClearPrincipalInertia(world, ship) == 3,
                    "there is no controller whose override could be cleared");
            inertia.set(JAVA_DOUBLE, 0, -1.0);
            inertia.set(JAVA_DOUBLE, 8, -1.0);
            inertia.set(JAVA_DOUBLE, 16, -1.0);
            check(cosmosFlightPrincipalInertiaOut(world, ship, inertia.address()) == 0,
                    "a body without a controller has no inertia in effect");
            check(slot(inertia, 0) == -1.0 && slot(inertia, 1) == -1.0 && slot(inertia, 2) == -1.0,
                    "a failed read must leave the buffer untouched");
            check(cosmosFlightSetPrincipalInertia(0, ship, 1.0, 1.0, 1.0) == 1,
                    "a null world is ERR_NULL_POINTER");

            // ── Frame graph: the satellite constructor (additive, ABI 8) ─────
            // The C entry applies the validator's rule at construction: a satellite is a
            // body orbiting a *planet*, so `Universe -> Satellite` is refused instead of
            // being built quietly and reported by `validate_structure` much later. The
            // fixture builds the shortest chain that declares the levels in question: an
            // unannotated root (the compatibility path for old graphs) -> a Galaxy -> a
            // Planet.
            int root = cosmosFrameAddRoot(world);
            check(root >= 1, "root frame creation failed, error " + abiLastErrorCode());
            int galaxy = cosmosFrameAddChildLeveled(world, root, 1.0e26, 0.0, 0.0, LEVEL_GALAXY);
            check(galaxy >= 1, "galaxy frame creation failed, error " + abiLastErrorCode());
            int planet = cosmosFrameAddChildLeveled(world, galaxy, 1.0e16, 0.0, 0.0, LEVEL_PLANET);
            check(planet >= 1, "planet frame creation failed, error " + abiLastErrorCode());
            check(cosmosFrameLevel(world, planet) == LEVEL_PLANET,
                    "the planet frame must declare level " + LEVEL_PLANET);

            // The Moon's semi-major axis is 3.844e8 m *in the planet frame*, which is the
            // same offset shape `cosmosFrameAddChild` takes.
            int moon = cosmosFrameAddSatellite(world, planet, "Moon", 3.844e8, 0.0, 0.0);
            check(moon >= 1, "a satellite under a planet must be created, error " + abiLastErrorCode());
            check(moon != planet && moon != galaxy, "the satellite is a new frame");
            check(cosmosFrameLevel(world, moon) == LEVEL_SATELLITE,
                    "a satellite frame declares the finest level");
            check("Moon".equals(cosmosFrameName(world, moon)),
                    "the name given at construction must round-trip");

            // A non-planet parent is refused and allocates nothing. The constructor answers
            // 0/1, so the specific code can only arrive through the error slot.
            check(cosmosFrameAddSatellite(world, galaxy, "Moon", 3.844e8, 0.0, 0.0) == 0,
                    "a satellite must not hang under a galaxy");
            check(abiLastErrorCode() == FRAME_LEVEL_OUT_OF_ORDER,
                    "the refusal must be COSMOS_FRAME_LEVEL_OUT_OF_ORDER, got " + abiLastErrorCode());
            check(cosmosFrameAddSatellite(world, moon, "Tiny", 1.0e4, 0.0, 0.0) == 0,
                    "a satellite cannot orbit a satellite");
            check(abiLastErrorCode() == FRAME_LEVEL_OUT_OF_ORDER,
                    "the same-level case is the level-order code too, got " + abiLastErrorCode());

            // Names are not unique keys: a second satellite of the same planet with the same
            // name is a *different* frame, because nothing looks a satellite up by name.
            int second = cosmosFrameAddSatellite(world, planet, "Moon", 7.0e7, 0.0, 0.0);
            check(second >= 1 && second != moon,
                    "a duplicate name must create a second frame, error " + abiLastErrorCode());
            check("Moon".equals(cosmosFrameName(world, second)),
                    "the second frame carries its own name");

            // A Java null name is the C "unnamed" satellite (null pointer, length 0).
            int unnamed = cosmosFrameAddSatellite(world, planet, null, 1.0e7, 0.0, 0.0);
            check(unnamed >= 1, "an unnamed satellite must be created, error " + abiLastErrorCode());
            check(cosmosFrameName(world, unnamed) == null, "an unnamed satellite has no name");

            // A non-finite origin and an unknown parent are refused before a frame exists;
            // neither carries a name, so the two failures are told apart by the code alone.
            check(cosmosFrameAddSatellite(world, planet, "Bad", Double.NaN, 0.0, 0.0) == 0,
                    "a non-finite origin is refused");
            check(abiLastErrorCode() == ERR_INVALID_ARGUMENT,
                    "a non-finite origin is ERR_INVALID_ARGUMENT, got " + abiLastErrorCode());
            check(cosmosFrameAddSatellite(world, 9999, "Ghost", 0.0, 0.0, 0.0) == 0,
                    "an unknown parent is refused");
            check(abiLastErrorCode() == FRAME_UNKNOWN_FRAME,
                    "an unknown parent is COSMOS_FRAME_UNKNOWN_FRAME, got " + abiLastErrorCode());
            check(cosmosFrameAddSatellite(0, planet, "Moon", 0.0, 0.0, 0.0) == 0,
                    "a null world is refused");
            check(abiLastErrorCode() == ERR_NULL_POINTER,
                    "a null world is ERR_NULL_POINTER, got " + abiLastErrorCode());

            // 步进正常（recenter 后物理不被破坏）。
            // cosmosWorldStep 返回的是「推进秒数 ×1000」（dt=1.0 → 1000），
            // 负数才是编码后的 StepResult；这里只要求它确实推进了。
            check(cosmosWorldStep(world, 1.0) > 0, "step after recenter");

            System.out.println("JNI cosmos floating-origin smoke test passed");
        } finally {
            cosmosWorldDestroy(world);
        }
    }
}
