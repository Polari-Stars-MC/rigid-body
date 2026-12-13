package org.polaris2023.mps;

/**
 * JNI smoke fixture — cosmos world: auto-recenter + floating origin.
 *
 * 与 {@code org.polaris2023.mps.rapier.RapierNative} 同款独立冒烟：
 * {@code System.load} 加载 mps 库后依次断言 cosmos 面 API。
 * 本文件只放声明；程序在 {@code MPSTest}。编译：javac 两个文件一起（独立于
 * 应用类路径）；运行：java org.polaris2023.mps.MPSTest /path/to/lib。
 *
 * 内存读回统一走 {@code segment.get(ValueLayout.JAVA_DOUBLE, index)}：
 * {@code MemorySegment} 从来没有 {@code getDouble(long)} / {@code setDouble(long,double)}
 * 这类按索引的便捷方法，只按 {@code ValueLayout} 取值（见 JDK 25 API 文档里的
 * {@code get(ValueLayout.OfDouble,long)}）。
 */
public final class MPSNative {
    private MPSNative() {}

    // ── Cosmos world lifecycle ──────────────────────────────────────────
    public static native long cosmosWorldCreate(double dt, int solverIterations, int ccdSubsteps,
            int orbitIntegration, int verletSubsteps, double nBodySofteningSq);
    public static native void cosmosWorldDestroy(long world);
    public static native int cosmosWorldStep(long world, double dt);
    public static native long cosmosSatelliteBuilder(double mass, double px, double py, double pz,
            double vx, double vy, double vz, double radius);
    public static native void cosmosBuilderDestroy(long builder);
    public static native long cosmosWorldInsertBody(long world, long builder);
    public static native int cosmosBodyTranslationOut(long world, long body, long outTranslation);

    // ── Floating origin ─────────────────────────────────────────────────
    /** 手动 recenter：以 (px,py,pz) 为新原点，offset 收 3×f64 平移量，返回 1/0。 */
    public static native int cosmosWorldRecenter(long world, double px, double py, double pz, long outOffset);
    /** 自动 recenter：pivot 距原点超 threshold 米才触发。返回 1 = 已平移。 */
    public static native int cosmosWorldAutoRecenter(long world, long pivot, double threshold, long outOffset);

    // ── Flight controller lifecycle (additive) ──────────────────────────
    /**
     * Attach a flight controller to {@code body}, replacing any controller already there.
     * 0 = success; 1 = null world; 3 = unknown body; 2 = the configuration is outside the
     * flight model's domain (nothing is stored).
     *
     * The 23 configuration arguments mirror {@code CosmosFlightConfig} in
     * {@code include/cosmos.h} field for field, in declaration order: main rotor (radius,
     * blades, chord, hinge offset, lift slope, zero-lift angle, {@code Cd0}, {@code k}),
     * the tail rotor's same eight fields, then rotor speed, flat-plate area, tail boom,
     * timestep, blade-element stations, air density and gravity.
     */
    public static native int cosmosFlightControllerCreate(long world, long body,
            double mainRadius, int mainBlades, double mainChord, double mainHingeOffset,
            double mainLiftSlope, double mainZeroLiftAlpha, double mainProfileCd0, double mainCdK,
            double tailRadius, int tailBlades, double tailChord, double tailHingeOffset,
            double tailLiftSlope, double tailZeroLiftAlpha, double tailProfileCd0, double tailCdK,
            double rotorOmega, double flatPlateArea, double tailBoom, double dt, int stations,
            double airDensity, double gravity);
    /** Dispose the controller of {@code body}. 0 = dropped; 1 = null world; 3 = none there. */
    public static native int cosmosFlightControllerDestroy(long world, long body);
    /** Whether {@code body} has a controller. Absence is the answer, not an error. */
    public static native boolean cosmosFlightControllerExists(long world, long body);

    // ── Flight principal inertia (additive) ─────────────────────────────
    /** Store the airframe's principal inertia (kg*m^2, body x/y/z) on the body's flight controller. */
    public static native int cosmosFlightSetPrincipalInertia(long world, long body,
            double ix, double iy, double iz);
    /** Drop the override, returning the trim solver to the thin-disc estimate. */
    public static native int cosmosFlightClearPrincipalInertia(long world, long body);
    /** Read the inertia in effect into 3 f64s at {@code out}; returns 3, or 0 on failure. */
    public static native int cosmosFlightPrincipalInertiaOut(long world, long body, long out);

    // ── Frame graph: the satellite constructor (additive, ABI 8) ────────
    /**
     * The error code of the last rejected entry on this thread (0 = the last call
     * succeeded). The frame constructor below answers with a single 0/1 verdict, so this is
     * the only way to tell "parent is not a planet" (1009) from "no such frame" (1001).
     */
    public static native int abiLastErrorCode();
    /** Create a root frame and return its id (>= 1; 0 = failure). */
    public static native int cosmosFrameAddRoot(long world);
    /** Create a child frame with a standard level under {@code parent}; returns its id. */
    public static native int cosmosFrameAddChildLeveled(long world, int parent,
            double dx, double dy, double dz, int level);
    /**
     * Create a satellite frame under the planet frame {@code parent}: the origin is the
     * displacement from the planet frame in metres, the name is diagnostics only (a Java
     * {@code null} means "unnamed"). Returns the new frame id (>= 1), or 0 on failure with
     * the reason in {@code abiLastErrorCode()}.
     */
    public static native int cosmosFrameAddSatellite(long world, long parent, String name,
            double ox, double oy, double oz);
    /** The level a frame declares; -1 = unannotated, -2 = the frame does not exist. */
    public static native int cosmosFrameLevel(long world, int frame);
    /** A frame's human-readable name; null when it has none or the frame does not exist. */
    public static native String cosmosFrameName(long world, int frame);
}
