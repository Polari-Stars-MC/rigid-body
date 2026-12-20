use dioxus::prelude::*;
use dioxus_i18n::t;

const SOL_S1_C3: &str = r##"public static native long cosmosWorldCreate(double dt, int solverIterations, int ccdSubsteps,
        int orbitIntegration, int verletSubsteps, double nBodySofteningSq);
public static native void cosmosWorldDestroy(long world);
public static native int cosmosWorldStep(long world, double dt);
public static native boolean cosmosWorldSetCentralBody(long world, int celestialId);
public static native int cosmosWorldAddCelestial(long world, int celestialId, int maxShDegree);
public static native int cosmosWorldAddMoon(long world, int moonIndex);
public static native long cosmosSatelliteBuilder(double mass, double px, double py, double pz,
        double vx, double vy, double vz, double radius);
public static native long cosmosWorldInsertBody(long world, long builder);
public static native int cosmosBodyTranslationOut(long world, long body, long outTranslation);
public static native int cosmosBodyLinvelOut(long world, long body, long outVelocity);
public static native boolean cosmosWorldAddNBody(long world, long body, double mass);
public static native double cosmosHillRadiusFor(long world, long body, double semiMajorAxis, double eccentricity);
public static native int abiLastErrorCode();"##;
const SOL_S2_C3: &str = r##"final double GM_SUN = 1.32712440018e20;          // ⟦m^3/s^2|m^3/s^2⟧
double[][] planets = {                            // ⟦a (m), e, mass (kg), radius (m)|a (m), e, mass (kg), radius (m)⟧
    {5.7909e10, 0.2056, 3.301e23, 2.44e6},        // ⟦Mercury|Mercury⟧
    {1.08209e11, 0.0068, 4.867e24, 6.05e6},       // ⟦Venus|Venus⟧
    {1.49598e11, 0.0167, 5.972e24, 6.37e6},       // ⟦Earth|Earth⟧
    {2.27939e11, 0.0934, 6.417e23, 3.39e6},       // ⟦Mars|Mars⟧
    {7.7857e11, 0.0489, 1.898e27, 7.00e7},        // ⟦Jupiter|Jupiter⟧
    {1.43353e12, 0.0565, 5.683e26, 5.82e7},       // ⟦Saturn|Saturn⟧
    {2.87246e12, 0.0457, 8.681e25, 2.54e7},       // ⟦Uranus|Uranus⟧
    {4.49506e12, 0.0113, 1.024e26, 2.46e7},       // ⟦Neptune|Neptune⟧
};

long world = cosmosWorldCreate(10.0, 8, 1, 2 /* ⟦Yoshida4|Yoshida4⟧ */, 1, 0.0);
cosmosWorldSetCentralBody(world, 0);
cosmosWorldAddCelestial(world, 0, 0);

long[] bodies = new long[planets.length];
for (int i = 0; i < planets.length; i++) {
    double a = planets[i][0], e = planets[i][1];
    double rp = a * (1.0 - e);                      // ⟦近日点距离|perihelion distance⟧
    double vp = Math.sqrt(GM_SUN * (1.0 + e) / rp); // ⟦近日点速度|perihelion speed⟧
    bodies[i] = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
            planets[i][2], rp, 0, 0, 0, vp, 0, planets[i][3]));
}

long advancedMs = 0;
for (int s = 0; s < 8640; s++) {                    // ⟦一天 = 86400 s / 10 s|one day = 86400 s / 10 s⟧
    int r = cosmosWorldStep(world, 10.0);
    if (r < 0) {                                    // ⟦跳过：查询错误槽|skipped: ask the error slot⟧
        System.out.println("skipped: " + r + " err=" + abiLastErrorCode());
        break;
    }
    advancedMs += r;                                // ⟦成功时报告毫秒|success reports milliseconds⟧
}
System.out.printf("advanced %.2f hours%n", advancedMs / 3.6e6);

String[] names = {"Mercury", "Venus", "Earth", "Mars", "Jupiter", "Saturn", "Uranus", "Neptune"};
try (Arena arena = Arena.ofConfined()) {
    MemorySegment p = arena.allocate(24);           // ⟦Vec3|Vec3⟧
    for (int i = 0; i < bodies.length; i++) {
        cosmosBodyTranslationOut(world, bodies[i], p.address());
        double x = p.get(ValueLayout.JAVA_DOUBLE, 0);
        double y = p.get(ValueLayout.JAVA_DOUBLE, 8);
        System.out.printf("%-8s longitude %6.2f deg   r = %.3e m%n",
                names[i], Math.toDegrees(Math.atan2(y, x)), Math.hypot(x, y));
    }
}
cosmosWorldDestroy(world);"##;
const SOL_S3_C3: &str = r##"final double GM_EARTH = 3.986004418e14;             // ⟦m^3/s^2|m^3/s^2⟧

long world = cosmosWorldCreate(10.0, 8, 1, 2 /* ⟦Yoshida4|Yoshida4⟧ */, 1, 0.0);
cosmosWorldSetCentralBody(world, 3);                // ⟦地球位于原点|Earth at the origin⟧
cosmosWorldAddCelestial(world, 3, 4);               // ⟦地球引力场，4 阶|Earth's field, degree 4⟧
if (cosmosWorldAddMoon(world, 0) < 0)               // ⟦月球作为引力源|the Moon as a gravity source⟧
    throw new IllegalStateException("moon source: " + abiLastErrorCode());

long moon = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        7.342e22, 3.844e8, 0, 0, 0, 1022.0, 0, 1.7374e6));   // ⟦384 400 km, 1.022 km/s|384 400 km, 1.022 km/s⟧
long geo = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        1000.0, 4.2164e7, 0, 0, 0, 3074.7, 0, 10.0));        // ⟦42 164 km, 3.0747 km/s|42 164 km, 3.0747 km/s⟧

for (int s = 0; s < 8640; s++) {                    // ⟦一天|one day⟧
    if (cosmosWorldStep(world, 10.0) < 0) { System.out.println("skipped"); break; }
}

try (Arena arena = Arena.ofConfined()) {
    MemorySegment p = arena.allocate(24);
    cosmosBodyTranslationOut(world, moon, p.address());
    double mx = p.get(ValueLayout.JAVA_DOUBLE, 0);
    double my = p.get(ValueLayout.JAVA_DOUBLE, 8);
    System.out.printf("moon r = %.4e m, phase %6.2f deg%n",
            Math.hypot(mx, my), Math.toDegrees(Math.atan2(my, mx)));

    // ⟦同一公式，质量比相差五个数量级|Same formula, mass ratios five orders of magnitude apart⟧
    System.out.printf("moon   Hill = %.3e m%n", cosmosHillRadiusFor(world, moon, 3.844e8, 0.0549));
    System.out.printf("GEO    Hill = %.3e m%n", cosmosHillRadiusFor(world, geo, 4.2164e7, 0.0));
}
cosmosWorldDestroy(world);"##;
const SOL_S4_C3: &str = r##"final double G = 6.6743e-11, M_SUN = 1.98892e30, AU = 1.495978707e11;

double d = 0.2 * AU, r = d / 2.0;
double vStar = Math.sqrt(G * M_SUN / (2.0 * d));          // ⟦47.1 km/s|47.1 km/s⟧

long world = cosmosWorldCreate(10.0, 8, 1, 2 /* ⟦Yoshida4|Yoshida4⟧ */, 1, (5.0e9) * (5.0e9));
long starA = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        M_SUN, -r, 0, 0, 0, -vStar, 0, 7.0e8));
long starB = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        M_SUN,  r, 0, 0, 0,  vStar, 0, 7.0e8));
cosmosWorldAddNBody(world, starA, M_SUN);                  // ⟦两两吸引：缺一个就不是双星|pairwise attraction: one missing and it is not a binary⟧
cosmosWorldAddNBody(world, starB, M_SUN);

// ⟦P 型行星：1 AU，像围绕一颗 2 M_sun 恒星一样绕质心运动|P-type planet: 1 AU, orbiting the barycentre as one 2 M_sun star⟧
double rp = 1.0 * AU, vp = Math.sqrt(G * 2.0 * M_SUN / rp);
long planet = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        3.0e24, rp, 0, 0, 0, vp, 0, 7.0e7));

// ⟦引力弹弓：瞄准 tEnc 后 starB 所在的位置，再加 4e9 m 的撞击参数|Slingshot: aim where starB will be after tEnc, plus a 4e9 m impact parameter⟧
double tEnc = 2.0e5;                                       // ⟦约 2.3 天|about 2.3 days⟧
double theta = vStar * tEnc / r;                           // ⟦恒星扫过的角度|angle the star sweeps⟧
double bx = r * Math.cos(theta), by = r * Math.sin(theta);
double sx = bx + 3.0e10, sy = by - 3.0e10;                 // ⟦发射点|launch point⟧
double ax = bx + 4.0e9,  ay = by + 4.0e9;                  // ⟦瞄准点|aim point⟧
long probe = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        1000.0, sx, sy, 0, (ax - sx) / tEnc, (ay - sy) / tEnc, 0, 10.0));

try (Arena arena = Arena.ofConfined()) {
    MemorySegment v = arena.allocate(24), p = arena.allocate(24);
    cosmosBodyLinvelOut(world, probe, v.address());
    double v0 = Math.hypot(v.get(ValueLayout.JAVA_DOUBLE, 0), v.get(ValueLayout.JAVA_DOUBLE, 8));

    for (int s = 0; s < 20000; s++) {                      // ⟦2e5 s，每步 10 s|2e5 s, 10 s per step⟧
        if (cosmosWorldStep(world, 10.0) < 0) break;
    }

    cosmosBodyLinvelOut(world, probe, v.address());
    double v1 = Math.hypot(v.get(ValueLayout.JAVA_DOUBLE, 0), v.get(ValueLayout.JAVA_DOUBLE, 8));

    cosmosBodyTranslationOut(world, starA, p.address());
    double ax2 = p.get(ValueLayout.JAVA_DOUBLE, 0), ay2 = p.get(ValueLayout.JAVA_DOUBLE, 8);
    cosmosBodyTranslationOut(world, starB, p.address());
    double bx2 = p.get(ValueLayout.JAVA_DOUBLE, 0), by2 = p.get(ValueLayout.JAVA_DOUBLE, 8);

    System.out.printf("probe %.1f -> %.1f km/s (%+.1f%%)%n",
            v0 / 1e3, v1 / 1e3, (v1 / v0 - 1.0) * 100.0);
    System.out.printf("binary separation %.4f AU (started at %.4f AU)%n",
            Math.hypot(bx2 - ax2, by2 - ay2) / AU, d / AU);
}
cosmosWorldDestroy(world);"##;
const SOL_S5_C3: &str = r##"final double G = 6.6743e-11, M_SUN = 1.98892e30, AU = 1.495978707e11;

// ⟦内双星：0.2 AU，1 M_sun + 1 M_sun|inner binary: 0.2 AU, 1 M_sun + 1 M_sun⟧
double dIn = 0.2 * AU, rIn = dIn / 2.0;
double vIn = Math.sqrt(G * M_SUN / (2.0 * dIn));

// ⟦外层：第三颗 1 M_sun 恒星位于 5 AU；整个系统以零净动量绕质心运动|outer: a third 1 M_sun star at 5 AU; the whole system orbits the barycentre with zero net momentum⟧
double dOut = 5.0 * AU, mTot = 3.0 * M_SUN;
double vRel = Math.sqrt(G * mTot / dOut);
double vAB = vRel * (M_SUN / mTot);            // ⟦AB 对（2M）移动更慢|the AB pair (2M) moves slower⟧
double vC  = vRel * (2.0 * M_SUN / mTot);
double ab0 = -dOut * (M_SUN / mTot);           // ⟦AB 质心所在位置|where the AB barycentre sits⟧
double c0  =  dOut * (2.0 * M_SUN / mTot);     // ⟦C 所在位置|where C sits⟧

long world = cosmosWorldCreate(10.0, 8, 1, 2 /* ⟦Yoshida4|Yoshida4⟧ */, 1, (5.0e9) * (5.0e9));
long starA = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        M_SUN, ab0 - rIn, 0, 0, 0, vAB - vIn, 0, 7.0e8));
long starB = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        M_SUN, ab0 + rIn, 0, 0, 0, vAB + vIn, 0, 7.0e8));
long starC = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        M_SUN, c0, 0, 0, 0, vC, 0, 7.0e8));
cosmosWorldAddNBody(world, starA, M_SUN);
cosmosWorldAddNBody(world, starB, M_SUN);
cosmosWorldAddNBody(world, starC, M_SUN);       // ⟦没有这一项，第三颗恒星只是摆设|without this one the third star is decoration⟧

// ⟦引力弹弓：外层恒星较慢，因此瞄准它 1.6e5 s 后的位置并加上 3.5e9 m 的偏移|Slingshot: the outer star is slow, so aim at its position 1.6e5 s out plus a 3.5e9 m offset⟧
double tEnc = 1.6e5;
double cx = c0, cy = vC * tEnc;
double sx = cx + 3.0e10, sy = cy - 3.0e10;
double ax = cx + 3.5e9,  ay = cy + 3.5e9;
long probe = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        1000.0, sx, sy, 0, (ax - sx) / tEnc, (ay - sy) / tEnc, 0, 10.0));

for (int s = 0; s < 16000; s++) {
    if (cosmosWorldStep(world, 10.0) < 0) break;
}
cosmosWorldDestroy(world);"##;
const SOL_S6_C3: &str = r##"// ⟦CosmosBeltSpec 是 112 字节的 repr(C) 记录：parent@0、mu@8、a_min@16、a_max@24，|CosmosBeltSpec is a 112-byte repr(C) record: parent@0, mu@8, a_min@16, a_max@24,⟧
// ⟦e_min@32, e_max@40, inc_min@48, inc_max@56, phase_min@64, phase_max@72,|e_min@32, e_max@40, inc_min@48, inc_max@56, phase_min@64, phase_max@72,⟧
// ⟦radius_min@80, radius_max@88, count@96, seed@104|radius_min@80, radius_max@88, count@96, seed@104⟧
public static native int cosmosBeltValidate(long spec);
public static native int cosmosBeltParticle(long spec, long index, long outParticle);
public static native int cosmosBeltParticlesNear(long spec, int frame, double x, double y, double z,
        double radius, int budget, long outParticles, int capacity, long outWritten);

final double G = 6.6743e-11, M_SUN = 1.98892e30, AU = 1.495978707e11;

long world = cosmosWorldCreate(10.0, 8, 1, 2 /* ⟦Yoshida4|Yoshida4⟧ */, 1, 0.0);
int root = cosmosFrameAddRoot(world);                      // ⟦带所依附的坐标系|the frame the belt hangs under⟧

try (Arena arena = Arena.ofConfined()) {
    MemorySegment spec = arena.allocate(112, 8);           // ⟦CosmosBeltSpec|CosmosBeltSpec⟧
    spec.set(ValueLayout.JAVA_INT, 0, root);               // ⟦parent|parent⟧
    spec.set(ValueLayout.JAVA_DOUBLE, 8, G * M_SUN);       // ⟦mu：太阳|mu: the Sun⟧
    spec.set(ValueLayout.JAVA_DOUBLE, 16, 2.2 * AU);       // ⟦a_min：主带内缘|a_min: inner edge of the main belt⟧
    spec.set(ValueLayout.JAVA_DOUBLE, 24, 3.3 * AU);       // ⟦a_max|a_max⟧
    spec.set(ValueLayout.JAVA_DOUBLE, 32, 0.0);            // ⟦e_min|e_min⟧
    spec.set(ValueLayout.JAVA_DOUBLE, 40, 0.2);            // ⟦e_max|e_max⟧
    spec.set(ValueLayout.JAVA_DOUBLE, 48, 0.0);            // ⟦inc_min|inc_min⟧
    spec.set(ValueLayout.JAVA_DOUBLE, 56, 0.2);            // ⟦inc_max|inc_max⟧
    spec.set(ValueLayout.JAVA_DOUBLE, 64, 0.0);            // ⟦phase_min|phase_min⟧
    spec.set(ValueLayout.JAVA_DOUBLE, 72, 2 * Math.PI);    // ⟦phase_max|phase_max⟧
    spec.set(ValueLayout.JAVA_DOUBLE, 80, 1.0e3);          // ⟦radius_min|radius_min⟧
    spec.set(ValueLayout.JAVA_DOUBLE, 88, 5.0e5);          // ⟦radius_max|radius_max⟧
    spec.set(ValueLayout.JAVA_LONG, 96, 100_000L);         // ⟦count：标称数量|count: the nominal population⟧
    spec.set(ValueLayout.JAVA_LONG, 104, 42L);             // ⟦seed：改动它以得到另一条带|seed: change it for another belt⟧

    if (cosmosBeltValidate(spec.address()) != 0)
        throw new IllegalStateException("belt spec rejected: " + abiLastErrorCode());

    // ⟦推导刚体 7：其位置在带的父坐标系中，半径在范围内|Derive body 7: its position is in the belt's parent frame, its radius in range⟧
    MemorySegment p = arena.allocate(40, 8);               // ⟦CosmosBeltParticle|CosmosBeltParticle⟧
    cosmosBeltParticle(spec.address(), 7, p.address());
    System.out.printf("body 7: frame=%d  (%.3e, %.3e, %.3e) m, R=%.0f m%n",
            p.get(ValueLayout.JAVA_INT, 0),
            p.get(ValueLayout.JAVA_DOUBLE, 8),
            p.get(ValueLayout.JAVA_DOUBLE, 16),
            p.get(ValueLayout.JAVA_DOUBLE, 24),
            p.get(ValueLayout.JAVA_DOUBLE, 32));

    // ⟦用于渲染的近场采样：开销由预算而非粒子数量决定|Near-field sample for rendering: the cost is the budget, not the population⟧
    MemorySegment hits = arena.allocate(40L * 64, 8);
    MemorySegment written = arena.allocate(4);
    int status = cosmosBeltParticlesNear(spec.address(), root,
            2.7 * AU, 0.0, 0.0, 10.0 * AU, 20_000,
            hits.address(), 64, written.address());
    System.out.printf("%d hits (status=%d%s)%n",
            written.get(ValueLayout.JAVA_INT, 0), status,
            status != 0 ? ", truncated by capacity" : "");
}
cosmosWorldDestroy(world);"##;
const SOL_S7_C3: &str = r##"final double G = 6.6743e-11, M_SUN = 1.98892e30, AU = 1.495978707e11;

// ⟦紧凑分层三星：0.05 AU 内双星、0.3 AU 外层恒星（按演示四放置）|Compact hierarchical triple: 0.05 AU inner binary, 0.3 AU outer star (placed as in demo four)⟧
double dIn = 0.05 * AU, rIn = dIn / 2.0;
double vIn = Math.sqrt(G * M_SUN / (2.0 * dIn));
double dOut = 0.3 * AU, mTot = 3.0 * M_SUN;
double vRel = Math.sqrt(G * mTot / dOut);
double vAB = vRel * (M_SUN / mTot), vC = vRel * (2.0 * M_SUN / mTot);
double ab0 = -dOut * (M_SUN / mTot), c0 = dOut * (2.0 * M_SUN / mTot);

long world = cosmosWorldCreate(10.0, 8, 1, 2 /* ⟦Yoshida4|Yoshida4⟧ */, 1, (2.0e9) * (2.0e9));
long starA = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        M_SUN, ab0 - rIn, 0, 0, 0, vAB - vIn, 0, 7.0e8));
long starB = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        M_SUN, ab0 + rIn, 0, 0, 0, vAB + vIn, 0, 7.0e8));
long starC = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        M_SUN, c0, 0, 0, 0, vC, 0, 7.0e8));
cosmosWorldAddNBody(world, starA, M_SUN);
cosmosWorldAddNBody(world, starB, M_SUN);
cosmosWorldAddNBody(world, starC, M_SUN);

// ⟦探测器：位于外层恒星外 3e10 m，沿 -x，并在 y 方向偏移 8e9 m|The probe: 3e10 m outside the outer star, along -x, with an 8e9 m offset in y⟧
long probe = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        1000.0, c0 + 3.0e10, 8.0e9, 0, -2.0e5, 0, 0, 10.0));

try (Arena arena = Arena.ofConfined()) {
    MemorySegment p = arena.allocate(24), v = arena.allocate(24);
    cosmosBodyLinvelOut(world, probe, v.address());
    double v0 = Math.hypot(v.get(ValueLayout.JAVA_DOUBLE, 0), v.get(ValueLayout.JAVA_DOUBLE, 8));

    double minC = Double.POSITIVE_INFINITY, minAB = Double.POSITIVE_INFINITY;
    for (int s = 0; s < 30000; s++) {                      // ⟦3e5 s，每步 10 s|3e5 s, 10 s per step⟧
        if (cosmosWorldStep(world, 10.0) < 0) break;

        cosmosBodyTranslationOut(world, probe, p.address());
        double px = p.get(ValueLayout.JAVA_DOUBLE, 0), py = p.get(ValueLayout.JAVA_DOUBLE, 8);
        cosmosBodyTranslationOut(world, starC, p.address());
        minC = Math.min(minC, Math.hypot(px - p.get(ValueLayout.JAVA_DOUBLE, 0),
                                         py - p.get(ValueLayout.JAVA_DOUBLE, 8)));

        cosmosBodyTranslationOut(world, starA, p.address());
        double ax = p.get(ValueLayout.JAVA_DOUBLE, 0), ay = p.get(ValueLayout.JAVA_DOUBLE, 8);
        cosmosBodyTranslationOut(world, starB, p.address());
        double bx = p.get(ValueLayout.JAVA_DOUBLE, 0), by = p.get(ValueLayout.JAVA_DOUBLE, 8);
        minAB = Math.min(minAB, Math.hypot(px - (ax + bx) / 2.0, py - (ay + by) / 2.0));
    }

    cosmosBodyLinvelOut(world, probe, v.address());
    double v1 = Math.hypot(v.get(ValueLayout.JAVA_DOUBLE, 0), v.get(ValueLayout.JAVA_DOUBLE, 8));

    System.out.printf("outer star pass %.2e m; then inner pair %.2e m%n", minC, minAB);
    System.out.printf("speed %.1f -> %.1f km/s (%+.0f%%)%n", v0 / 1e3, v1 / 1e3, (v1 / v0 - 1.0) * 100.0);
}
cosmosWorldDestroy(world);"##;
const SOL_S8_C3: &str = r##"// ⟦n 颗等质量恒星在环上的正确圆轨道速度|The correct circular speed for n equal stars on a ring⟧
static double ringSpeed(int n, double radius) {
    double sum = 0.0;
    for (int k = 1; k < n; k++) sum += 1.0 / Math.sin(Math.PI * k / n);
    return Math.sqrt(6.6743e-11 * 1.98892e30 * sum / (4.0 * radius));
}

// ⟦运行 `crossings` 次穿越并返回最差的相对半径偏差|Run `crossings` crossing times and return the worst relative radius deviation⟧
static double preview(int n, double radius, double crossings) {
    final double M_SUN = 1.98892e30;
    long world = cosmosWorldCreate(10.0, 8, 1, 2 /* ⟦Yoshida4|Yoshida4⟧ */, 1, (5.0e8) * (5.0e8));
    double v = ringSpeed(n, radius);

    long[] stars = new long[n];
    for (int i = 0; i < n; i++) {
        double th = 2.0 * Math.PI * i / n;
        stars[i] = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
                M_SUN, radius * Math.cos(th), radius * Math.sin(th), 0,
                -v * Math.sin(th), v * Math.cos(th), 0, 7.0e8));
    }
    for (long s : stars) cosmosWorldAddNBody(world, s, M_SUN);

    double tCross = Math.sqrt(radius * radius * radius / (6.6743e-11 * n * M_SUN));
    int steps = (int) (crossings * tCross / 10.0);
    double worst = 0.0;

    try (Arena arena = Arena.ofConfined()) {
        MemorySegment p = arena.allocate(24);
        for (int s = 0; s < steps; s++) {
            if (cosmosWorldStep(world, 10.0) < 0) break;
            if (s % 50 != 0) continue;
            for (long star : stars) {
                cosmosBodyTranslationOut(world, star, p.address());
                double r = Math.hypot(p.get(ValueLayout.JAVA_DOUBLE, 0),
                                      p.get(ValueLayout.JAVA_DOUBLE, 8));
                worst = Math.max(worst, Math.abs(r - radius) / radius);
            }
        }
    }
    cosmosWorldDestroy(world);
    return worst;
}

// ⟦预览三种构型|Preview three configurations⟧
double radius = 0.02 * 1.495978707e11;
System.out.printf("N=2 %.1f%%   N=3 %.1f%%   N=5 %.1f%%%n",
        preview(2, radius, 6) * 100.0,
        preview(3, radius, 6) * 100.0,
        preview(5, radius, 6) * 100.0);"##;
const SOL_S9_C5: &str = r##"final double G = 6.6743e-11, M_SUN = 1.98892e30, AU = 1.495978707e11;
final int N_SUNS = 10;
final double RING_R = 0.05 * AU, PLANET_R = 0.3 * AU, PLANET_MASS = 5.972e24;

// ⟦正确的环速：中心引力加上环上邻居的引力|The correct ring speed: the centre's pull plus the ring neighbours'⟧
static double ringSpeed(int ring, double radius) {
    double sum = 0.0;
    for (int k = 1; k < ring; k++) sum += 1.0 / Math.sin(Math.PI * k / ring);
    double central = 6.6743e-11 * 1.98892e30 / radius;
    double neighbours = 6.6743e-11 * 1.98892e30 / (4.0 * radius) * sum;
    return Math.sqrt(central + neighbours);
}

static long sun(long world, double mass, double px, double py, double pz,
                double vx, double vy, double vz) {
    long b = cosmosWorldInsertBody(world,
            cosmosSatelliteBuilder(mass, px, py, pz, vx, vy, vz, 7.0e8));
    cosmosWorldAddNBody(world, b, mass);           // ⟦每颗太阳都需要其 n 体质量|every sun needs its n-body mass⟧
    return b;
}

// ⟦── 第一阶段：十颗太阳 ──|── Phase one: ten suns ──⟧
long w1 = cosmosWorldCreate(10.0, 1 /* ⟦solver|solver⟧ */, 0 /* ⟦ccd|ccd⟧ */, 2 /* ⟦Yoshida4|Yoshida4⟧ */, 1, (2.0e9) * (2.0e9));
sun(w1, M_SUN, 0, 0, 0, 0, 0, 0);                  // ⟦位于质心的太阳|the sun at the barycentre⟧
double vRing = ringSpeed(N_SUNS - 1, RING_R);
for (int i = 0; i < N_SUNS - 1; i++) {
    double th = 2.0 * Math.PI * i / (N_SUNS - 1);
    sun(w1, M_SUN, RING_R * Math.cos(th), RING_R * Math.sin(th), 0,
            -vRing * Math.sin(th), vRing * Math.cos(th), 0);
}
double v10 = Math.sqrt(G * N_SUNS * M_SUN / PLANET_R);   // ⟦172 km/s|172 km/s⟧
long planet = cosmosWorldInsertBody(w1, cosmosSatelliteBuilder(
        PLANET_MASS, PLANET_R, 0, 0, 0, v10, 0, 7.0e7));

for (int s = 0; s < 5000; s++) cosmosWorldStep(w1, 10.0);   // ⟦5e4 s|5e4 s⟧
double[] state = readState(w1, planet);                     // ⟦{x, y, z, vx, vy, vz}|{x, y, z, vx, vy, vz}⟧
cosmosWorldDestroy(w1);

// ⟦── 九支箭：把状态带入只有一颗太阳的世界 ──|── The nine arrows: carry the state into a world that only has one sun ──⟧
long w2 = cosmosWorldCreate(10.0, 1, 0, 2, 1, (2.0e9) * (2.0e9));
sun(w2, M_SUN, 0, 0, 0, 0, 0, 0);
long survivor = cosmosWorldInsertBody(w2, cosmosSatelliteBuilder(PLANET_MASS,
        state[0], state[1], state[2], state[3], state[4], state[5], 7.0e7));

double r0 = Math.hypot(state[0], state[1]);
double v0 = Math.hypot(state[3], state[4]);
System.out.printf("after the arrows: v = %.1f km/s, escape = %.1f km/s (%.2fx)%n",
        v0 / 1e3, Math.sqrt(2 * G * M_SUN / r0) / 1e3, v0 / Math.sqrt(2 * G * M_SUN / r0));

for (int s = 0; s < 5000; s++) cosmosWorldStep(w2, 10.0);
double[] drifting = readState(w2, survivor);
System.out.printf("after 5e4 s: radius %.4e -> %.4e m (leaving)%n",
        r0, Math.hypot(drifting[0], drifting[1]));
cosmosWorldDestroy(w2);

// ⟦── 第三阶段：圆盘（或多一支箭）带走多余能量 ──|── Phase three: the disc (or one more arrow) takes the excess energy away ──⟧
long w3 = cosmosWorldCreate(10.0, 1, 0, 2, 1, (2.0e9) * (2.0e9));
sun(w3, M_SUN, 0, 0, 0, 0, 0, 0);
double r3 = Math.hypot(drifting[0], drifting[1]);
double vCirc = Math.sqrt(G * M_SUN / r3);
double k = vCirc / Math.hypot(drifting[3], drifting[4]);   // ⟦~0.314|~0.314⟧
long settled = cosmosWorldInsertBody(w3, cosmosSatelliteBuilder(PLANET_MASS,
        drifting[0], drifting[1], drifting[2],
        drifting[3] * k, drifting[4] * k, drifting[5] * k, 7.0e7));

for (int s = 0; s < 5000; s++) cosmosWorldStep(w3, 10.0);
double[] after = readState(w3, settled);
System.out.printf("phase three: radius %.4e -> %.4e m, period %.1f days (Kepler at 0.3 AU ~ 61)%n",
        r3, Math.hypot(after[0], after[1]), 2 * Math.PI * r3 / vCirc / 86400.0);
cosmosWorldDestroy(w3);"##;

const SOL_S9_C5_C: &str = r##"/* ⟦C 中的 SOL_S9_C5：十颗太阳、行星的逃逸，以及捕获它的圆盘。|SOL_S9_C5 in C: ten suns, the planet's escape, and the disc that catches it.⟧ */
#include "cosmos.h"
#include <math.h>
#include <stdio.h>

#define G           6.6743e-11
#define M_SUN       1.98892e30
#define AU          1.495978707e11
#define N_SUNS      10
#define RING_R      (0.05 * AU)
#define PLANET_R    (0.3 * AU)
#define PLANET_MASS 5.972e24

/* ⟦正确的环速：中心引力加上环上邻居的引力。|The correct ring speed: the centre's pull plus the ring neighbours'.⟧ */
static double ring_speed(int ring, double radius) {
    double sum = 0.0;
    for (int k = 1; k < ring; k++) sum += 1.0 / sin(3.141592653589793 * k / ring);
    double central = G * M_SUN / radius;
    double neighbours = G * M_SUN / (4.0 * radius) * sum;
    return sqrt(central + neighbours);
}

static uint64_t insert_sun(struct CosmosWorld *world, double mass,
                           double px, double py, double pz,
                           double vx, double vy, double vz) {
    uint64_t b = cosmos_world_insert_body(world,
            cosmos_satellite_builder(mass, px, py, pz, vx, vy, vz, 7.0e8));
    cosmos_world_add_n_body(world, b, mass);       /* ⟦每颗太阳都需要其 n 体质量|every sun needs its n-body mass⟧ */
    return b;
}

/* ⟦{x, y, z, vx, vy, vz}：两个 out 参数，每次调用一个。|{x, y, z, vx, vy, vz}: two out entries, one call each.⟧ */
static void read_state(struct CosmosWorld *world, uint64_t body, double state[6]) {
    struct Vec3 p, v;
    cosmos_body_translation_out(world, body, &p);
    cosmos_body_linvel_out(world, body, &v);
    state[0] = p.x; state[1] = p.y; state[2] = p.z;
    state[3] = v.x; state[4] = v.y; state[5] = v.z;
}

int main(void) {
    double state[6], drifting[6], after[6];

    /* ⟦-- 第一阶段：十颗太阳 --|-- Phase one: ten suns --⟧ */
    struct CosmosWorld *w1 = cosmos_world_create(10.0, 1 /* ⟦solver|solver⟧ */, 0 /* ⟦ccd|ccd⟧ */,
            2 /* ⟦Yoshida4|Yoshida4⟧ */, 1, (2.0e9) * (2.0e9));
    insert_sun(w1, M_SUN, 0, 0, 0, 0, 0, 0);       /* ⟦位于质心的太阳|the sun at the barycentre⟧ */
    double v_ring = ring_speed(N_SUNS - 1, RING_R);
    for (int i = 0; i < N_SUNS - 1; i++) {
        double th = 2.0 * 3.141592653589793 * i / (N_SUNS - 1);
        insert_sun(w1, M_SUN, RING_R * cos(th), RING_R * sin(th), 0,
                   -v_ring * sin(th), v_ring * cos(th), 0);
    }
    double v10 = sqrt(G * N_SUNS * M_SUN / PLANET_R);   /* ⟦172 km/s|172 km/s⟧ */
    uint64_t planet = cosmos_world_insert_body(w1, cosmos_satellite_builder(
            PLANET_MASS, PLANET_R, 0, 0, 0, v10, 0, 7.0e7));

    for (int s = 0; s < 5000; s++) cosmos_world_step(w1, 10.0);   /* ⟦5e4 s|5e4 s⟧ */
    read_state(w1, planet, state);
    cosmos_world_destroy(w1);

    /* ⟦-- 九支箭：把状态带入只有一颗太阳的世界 --|-- The nine arrows: carry the state into a world that only has one sun --⟧ */
    struct CosmosWorld *w2 = cosmos_world_create(10.0, 1, 0, 2, 1, (2.0e9) * (2.0e9));
    insert_sun(w2, M_SUN, 0, 0, 0, 0, 0, 0);
    uint64_t survivor = cosmos_world_insert_body(w2, cosmos_satellite_builder(PLANET_MASS,
            state[0], state[1], state[2], state[3], state[4], state[5], 7.0e7));

    double r0 = hypot(state[0], state[1]);
    double v0 = hypot(state[3], state[4]);
    printf("after the arrows: v = %.1f km/s, escape = %.1f km/s (%.2fx)\n",
           v0 / 1e3, sqrt(2 * G * M_SUN / r0) / 1e3, v0 / sqrt(2 * G * M_SUN / r0));

    for (int s = 0; s < 5000; s++) cosmos_world_step(w2, 10.0);
    read_state(w2, survivor, drifting);
    printf("after 5e4 s: radius %.4e -> %.4e m (leaving)\n",
           r0, hypot(drifting[0], drifting[1]));
    cosmos_world_destroy(w2);

    /* ⟦-- 第三阶段：圆盘（或多一支箭）带走多余能量 --|-- Phase three: the disc (or one more arrow) takes the excess energy away --⟧ */
    struct CosmosWorld *w3 = cosmos_world_create(10.0, 1, 0, 2, 1, (2.0e9) * (2.0e9));
    insert_sun(w3, M_SUN, 0, 0, 0, 0, 0, 0);
    double r3 = hypot(drifting[0], drifting[1]);
    double v_circ = sqrt(G * M_SUN / r3);
    double k = v_circ / hypot(drifting[3], drifting[4]);   /* ⟦~0.314|~0.314⟧ */
    uint64_t settled = cosmos_world_insert_body(w3, cosmos_satellite_builder(PLANET_MASS,
            drifting[0], drifting[1], drifting[2],
            drifting[3] * k, drifting[4] * k, drifting[5] * k, 7.0e7));

    for (int s = 0; s < 5000; s++) cosmos_world_step(w3, 10.0);
    read_state(w3, settled, after);
    printf("phase three: radius %.4e -> %.4e m, period %.1f days (Kepler at 0.3 AU ~ 61)\n",
           r3, hypot(after[0], after[1]), 2 * 3.141592653589793 * r3 / v_circ / 86400.0);
    cosmos_world_destroy(w3);
    return 0;
}"##;

const SOL_S9_C5_FFM: &str = r##"// ⟦SolarNineFfm.java -- 没有绑定层的同样三个阶段：每个入口都按|SolarNineFfm.java -- the same three phases with no binding layer: every entry by⟧
// ⟦其 C 符号名调用。|its C symbol name.⟧
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.MemoryLayout;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.SymbolLookup;
import java.lang.invoke.MethodHandle;

import static java.lang.foreign.ValueLayout.*;

public final class SolarNineFfm {
    private static final double G = 6.6743e-11, M_SUN = 1.98892e30, AU = 1.495978707e11;
    private static final int N_SUNS = 10;
    private static final double RING_R = 0.05 * AU, PLANET_R = 0.3 * AU, PLANET_MASS = 5.972e24;

    private static final MemoryLayout VEC3 = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
    // ⟦struct Bool 是一字节，因此 Bool 返回值是一个组，而非标量。|struct Bool is one byte, so a Bool return is a group, not a scalar.⟧
    private static final MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);
    private static final Linker LINKER = Linker.nativeLinker();

    private static MethodHandle fn(SymbolLookup lib, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(), fd);
    }

    // ⟦正确的环速：中心引力加上环上邻居的引力。|The correct ring speed: the centre's pull plus the ring neighbours'.⟧
    private static double ringSpeed(int ring, double radius) {
        double sum = 0.0;
        for (int k = 1; k < ring; k++) sum += 1.0 / Math.sin(Math.PI * k / ring);
        double central = G * M_SUN / radius;
        double neighbours = G * M_SUN / (4.0 * radius) * sum;
        return Math.sqrt(central + neighbours);
    }

    public static void main(String[] args) throws Throwable {
        System.load(args[0]);                        // ⟦mps-jni 动态库|the mps-jni cdylib⟧
        SymbolLookup lib = SymbolLookup.loaderLookup();

        try (Arena arena = Arena.ofConfined()) {
            MethodHandle supportsFfm = fn(lib, "abi_supports_ffm", FunctionDescriptor.of(BOOL));
            if (((MemorySegment) supportsFfm.invokeExact((SegmentAllocator) arena)).get(JAVA_BYTE, 0L) == 0) {
                throw new IllegalStateException("not an FFM-capable build");
            }

            MethodHandle worldCreate = fn(lib, "cosmos_world_create", FunctionDescriptor.of(
                    ADDRESS, C_DOUBLE, JAVA_INT, JAVA_INT, JAVA_INT, JAVA_INT, C_DOUBLE));
            MethodHandle satellite = fn(lib, "cosmos_satellite_builder", FunctionDescriptor.of(
                    ADDRESS, C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE,
                    C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE));
            MethodHandle insert = fn(lib, "cosmos_world_insert_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle addNBody = fn(lib, "cosmos_world_add_n_body",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_LONG, C_DOUBLE));
            MethodHandle step = fn(lib, "cosmos_world_step",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, C_DOUBLE));
            MethodHandle translation = fn(lib, "cosmos_body_translation_out",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG, ADDRESS));
            MethodHandle linvel = fn(lib, "cosmos_body_linvel_out",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG, ADDRESS));
            MethodHandle worldDestroy = fn(lib, "cosmos_world_destroy",
                    FunctionDescriptor.ofVoid(ADDRESS));

            MemorySegment p = arena.allocate(VEC3), v = arena.allocate(VEC3);

            // ⟦-- 第一阶段：十颗太阳 --|-- Phase one: ten suns --⟧
            MemorySegment w1 = (MemorySegment) worldCreate.invokeExact(
                    10.0, 1, 0, 2, 1, 2.0e9 * 2.0e9);
            if (w1.address() == 0L) throw new IllegalStateException("world creation failed");
            insertSun(insert, satellite, addNBody, w1, M_SUN, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
            double vRing = ringSpeed(N_SUNS - 1, RING_R);
            for (int i = 0; i < N_SUNS - 1; i++) {
                double th = 2.0 * Math.PI * i / (N_SUNS - 1);
                insertSun(insert, satellite, addNBody, w1, M_SUN,
                        RING_R * Math.cos(th), RING_R * Math.sin(th), 0.0,
                        -vRing * Math.sin(th), vRing * Math.cos(th), 0.0);
            }
            double v10 = Math.sqrt(G * N_SUNS * M_SUN / PLANET_R);   // ⟦172 km/s|172 km/s⟧
            long planet = (long) insert.invokeExact(w1, (MemorySegment) satellite.invokeExact(
                    PLANET_MASS, PLANET_R, 0.0, 0.0, 0.0, v10, 0.0, 7.0e7));
            if (planet == 0L) throw new IllegalStateException("planet insert failed");

            for (int s = 0; s < 5000; s++) {         // ⟦5e4 s|5e4 s⟧
                if ((int) step.invokeExact(w1, 10.0) < 0) break;
            }
            double[] state = readState(translation, linvel, w1, planet, p, v);
            worldDestroy.invokeExact(w1);

            // ⟦-- 九支箭：把状态带入只有一颗太阳的世界 --|-- The nine arrows: carry the state into a world that only has one sun --⟧
            MemorySegment w2 = (MemorySegment) worldCreate.invokeExact(
                    10.0, 1, 0, 2, 1, 2.0e9 * 2.0e9);
            if (w2.address() == 0L) throw new IllegalStateException("world creation failed");
            insertSun(insert, satellite, addNBody, w2, M_SUN, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
            long survivor = (long) insert.invokeExact(w2, (MemorySegment) satellite.invokeExact(
                    PLANET_MASS, state[0], state[1], state[2], state[3], state[4], state[5], 7.0e7));
            if (survivor == 0L) throw new IllegalStateException("survivor insert failed");

            double r0 = Math.hypot(state[0], state[1]);
            double v0 = Math.hypot(state[3], state[4]);
            System.out.printf("after the arrows: v = %.1f km/s, escape = %.1f km/s (%.2fx)%n",
                    v0 / 1e3, Math.sqrt(2 * G * M_SUN / r0) / 1e3,
                    v0 / Math.sqrt(2 * G * M_SUN / r0));

            for (int s = 0; s < 5000; s++) {
                if ((int) step.invokeExact(w2, 10.0) < 0) break;
            }
            double[] drifting = readState(translation, linvel, w2, survivor, p, v);
            System.out.printf("after 5e4 s: radius %.4e -> %.4e m (leaving)%n",
                    r0, Math.hypot(drifting[0], drifting[1]));
            worldDestroy.invokeExact(w2);

            // ⟦-- 第三阶段：圆盘（或多一支箭）带走多余能量 --|-- Phase three: the disc (or one more arrow) takes the excess energy away --⟧
            MemorySegment w3 = (MemorySegment) worldCreate.invokeExact(
                    10.0, 1, 0, 2, 1, 2.0e9 * 2.0e9);
            if (w3.address() == 0L) throw new IllegalStateException("world creation failed");
            insertSun(insert, satellite, addNBody, w3, M_SUN, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
            double r3 = Math.hypot(drifting[0], drifting[1]);
            double vCirc = Math.sqrt(G * M_SUN / r3);
            double k = vCirc / Math.hypot(drifting[3], drifting[4]);   // ⟦~0.314|~0.314⟧
            long settled = (long) insert.invokeExact(w3, (MemorySegment) satellite.invokeExact(
                    PLANET_MASS, drifting[0], drifting[1], drifting[2],
                    drifting[3] * k, drifting[4] * k, drifting[5] * k, 7.0e7));
            if (settled == 0L) throw new IllegalStateException("settled insert failed");

            for (int s = 0; s < 5000; s++) {
                if ((int) step.invokeExact(w3, 10.0) < 0) break;
            }
            double[] after = readState(translation, linvel, w3, settled, p, v);
            System.out.printf("phase three: radius %.4e -> %.4e m, period %.1f days (Kepler at 0.3 AU ~ 61)%n",
                    r3, Math.hypot(after[0], after[1]),
                    2 * Math.PI * r3 / vCirc / 86400.0);
            worldDestroy.invokeExact(w3);
        }
    }

    private static void insertSun(MethodHandle insert, MethodHandle satellite, MethodHandle addNBody,
                                  MemorySegment world, double mass,
                                  double px, double py, double pz,
                                  double vx, double vy, double vz) throws Throwable {
        long b = (long) insert.invokeExact(world,
                (MemorySegment) satellite.invokeExact(mass, px, py, pz, vx, vy, vz, 7.0e8));
        // ⟦每颗太阳都需要其 n 体质量，否则环只是摆设。|Every sun needs its n-body mass, or the ring is decoration.⟧
        byte added = (byte) addNBody.invokeExact(world, b, mass);
        if (b == 0L || added == 0) throw new IllegalStateException("sun insert failed");
    }

    private static double[] readState(MethodHandle translation, MethodHandle linvel,
                                      MemorySegment world, long body,
                                      MemorySegment p, MemorySegment v) throws Throwable {
        if ((int) translation.invokeExact(world, body, p) != 1) {
            throw new IllegalStateException("translation");
        }
        if ((int) linvel.invokeExact(world, body, v) != 1) {
            throw new IllegalStateException("linvel");
        }
        return new double[] {
                p.get(C_DOUBLE, 0L), p.get(C_DOUBLE, 8L), p.get(C_DOUBLE, 16L),
                v.get(C_DOUBLE, 0L), v.get(C_DOUBLE, 8L), v.get(C_DOUBLE, 16L)
        };
    }
}"##;

// The ten-sun scene from a Rust host: cosmos.h is the only contract, so the
// opaque handles, the by-value Vec3 and every entry are declared here.
const SOL_S9_C5_RUST: &str = r##"// ⟦solar_nine.rs -- 从 Rust 宿主通过 C ABI 执行同样的三个阶段。|solar_nine.rs -- the same three phases through the C ABI from a Rust host.⟧

use std::f64::consts::PI;

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Vec3 {
    x: f64,
    y: f64,
    z: f64,
}

// ⟦头文件中 struct Bool 是一字节；本程序不传入它，但|struct Bool is one byte in the header; this program passes none, but the⟧
// ⟦仍声明其布局，以保持镜像完整。|layout is declared so the mirror stays complete.⟧
#[repr(C)]
struct Bool {
    _0: u8,
}

#[repr(C)]
struct CosmosWorld {
    _private: [u8; 0],
}

#[repr(C)]
struct CosmosRigidBodyBuilder {
    _private: [u8; 0],
}

unsafe extern "C" {
    fn cosmos_world_create(
        dt: f64,
        solver_iterations: u32,
        ccd_substeps: u32,
        orbit_integration: u32,
        verlet_substeps: u32,
        n_body_softening_sq: f64,
    ) -> *mut CosmosWorld;
    fn cosmos_world_destroy(world: *mut CosmosWorld);
    fn cosmos_satellite_builder(
        mass: f64,
        px: f64,
        py: f64,
        pz: f64,
        vx: f64,
        vy: f64,
        vz: f64,
        radius: f64,
    ) -> *mut CosmosRigidBodyBuilder;
    fn cosmos_world_insert_body(
        world: *mut CosmosWorld,
        builder: *mut CosmosRigidBodyBuilder,
    ) -> u64;
    fn cosmos_world_add_n_body(world: *mut CosmosWorld, body: u64, mass: f64) -> u8;
    fn cosmos_world_step(world: *mut CosmosWorld, dt: f64) -> i32;
    fn cosmos_body_translation_out(world: *const CosmosWorld, body: u64, out: *mut Vec3) -> i32;
    fn cosmos_body_linvel_out(world: *const CosmosWorld, body: u64, out: *mut Vec3) -> i32;
}

const G: f64 = 6.6743e-11;
const M_SUN: f64 = 1.98892e30;
const AU: f64 = 1.495978707e11;
const N_SUNS: usize = 10;
const RING_R: f64 = 0.05 * AU;
const PLANET_R: f64 = 0.3 * AU;
const PLANET_MASS: f64 = 5.972e24;

// ⟦正确的环速：中心引力加上环上邻居的引力。|The correct ring speed: the centre's pull plus the ring neighbours'.⟧
fn ring_speed(ring: usize, radius: f64) -> f64 {
    let mut sum = 0.0;
    for k in 1..ring {
        sum += 1.0 / (PI * k as f64 / ring as f64).sin();
    }
    let central = G * M_SUN / radius;
    let neighbours = G * M_SUN / (4.0 * radius) * sum;
    (central + neighbours).sqrt()
}

// ⟦每颗太阳都需要其 n 体质量，否则环只是摆设。|Every sun needs its n-body mass, or the ring is decoration.⟧
unsafe fn insert_sun(
    world: *mut CosmosWorld,
    mass: f64,
    px: f64,
    py: f64,
    pz: f64,
    vx: f64,
    vy: f64,
    vz: f64,
) -> u64 {
    unsafe {
        let body = cosmos_world_insert_body(
            world,
            cosmos_satellite_builder(mass, px, py, pz, vx, vy, vz, 7.0e8),
        );
        assert_ne!(body, 0, "sun insert failed");
        assert_ne!(
            cosmos_world_add_n_body(world, body, mass),
            0,
            "n-body source"
        );
        body
    }
}

// ⟦{x, y, z, vx, vy, vz}：两个 out 参数，每次调用一个。|{x, y, z, vx, vy, vz}: two out entries, one call each.⟧
unsafe fn read_state(world: *mut CosmosWorld, body: u64) -> [f64; 6] {
    unsafe {
        let mut p = Vec3::default();
        let mut v = Vec3::default();
        assert_eq!(cosmos_body_translation_out(world, body, &mut p), 1);
        assert_eq!(cosmos_body_linvel_out(world, body, &mut v), 1);
        [p.x, p.y, p.z, v.x, v.y, v.z]
    }
}

fn main() {
    unsafe {
        // ⟦---- 第一阶段：十颗太阳 -------------------------------------------|---- Phase one: ten suns -------------------------------------------⟧
        let w1 = cosmos_world_create(10.0, 1, 0, 2, 1, 2.0e9 * 2.0e9);
        assert!(!w1.is_null(), "world creation failed");
        insert_sun(w1, M_SUN, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0); // ⟦位于质心|at the barycentre⟧
        let v_ring = ring_speed(N_SUNS - 1, RING_R);
        for i in 0..N_SUNS - 1 {
            let th = 2.0 * PI * i as f64 / (N_SUNS - 1) as f64;
            insert_sun(
                w1,
                M_SUN,
                RING_R * th.cos(),
                RING_R * th.sin(),
                0.0,
                -v_ring * th.sin(),
                v_ring * th.cos(),
                0.0,
            );
        }
        let v10 = (G * N_SUNS as f64 * M_SUN / PLANET_R).sqrt(); // ⟦172 km/s|172 km/s⟧
        let planet = cosmos_world_insert_body(
            w1,
            cosmos_satellite_builder(PLANET_MASS, PLANET_R, 0.0, 0.0, 0.0, v10, 0.0, 7.0e7),
        );
        assert_ne!(planet, 0, "planet insert failed");

        for _ in 0..5000 {
            // ⟦5e4 s|5e4 s⟧
            if cosmos_world_step(w1, 10.0) < 0 {
                break;
            }
        }
        let state = read_state(w1, planet);
        cosmos_world_destroy(w1);

        // ⟦---- 九支箭：把状态带入只有一颗太阳的世界 -----|---- The nine arrows: carry the state into a world with one sun -----⟧
        let w2 = cosmos_world_create(10.0, 1, 0, 2, 1, 2.0e9 * 2.0e9);
        assert!(!w2.is_null(), "world creation failed");
        insert_sun(w2, M_SUN, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        let survivor = cosmos_world_insert_body(
            w2,
            cosmos_satellite_builder(
                PLANET_MASS,
                state[0],
                state[1],
                state[2],
                state[3],
                state[4],
                state[5],
                7.0e7,
            ),
        );
        assert_ne!(survivor, 0, "survivor insert failed");

        let r0 = state[0].hypot(state[1]);
        let v0 = state[3].hypot(state[4]);
        println!(
            "after the arrows: v = {:.1} km/s, escape = {:.1} km/s ({:.2}x)",
            v0 / 1e3,
            (2.0 * G * M_SUN / r0).sqrt() / 1e3,
            v0 / (2.0 * G * M_SUN / r0).sqrt()
        );

        for _ in 0..5000 {
            if cosmos_world_step(w2, 10.0) < 0 {
                break;
            }
        }
        let drifting = read_state(w2, survivor);
        println!(
            "after 5e4 s: radius {:.4e} -> {:.4e} m (leaving)",
            r0,
            drifting[0].hypot(drifting[1])
        );
        cosmos_world_destroy(w2);

        // ⟦---- 第三阶段：圆盘带走多余能量 -------------|---- Phase three: the disc takes the excess energy away -------------⟧
        let w3 = cosmos_world_create(10.0, 1, 0, 2, 1, 2.0e9 * 2.0e9);
        assert!(!w3.is_null(), "world creation failed");
        insert_sun(w3, M_SUN, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        let r3 = drifting[0].hypot(drifting[1]);
        let v_circ = (G * M_SUN / r3).sqrt();
        let k = v_circ / drifting[3].hypot(drifting[4]); // ⟦~0.314|~0.314⟧
        let settled = cosmos_world_insert_body(
            w3,
            cosmos_satellite_builder(
                PLANET_MASS,
                drifting[0],
                drifting[1],
                drifting[2],
                drifting[3] * k,
                drifting[4] * k,
                drifting[5] * k,
                7.0e7,
            ),
        );
        assert_ne!(settled, 0, "settled insert failed");

        for _ in 0..5000 {
            if cosmos_world_step(w3, 10.0) < 0 {
                break;
            }
        }
        let after = read_state(w3, settled);
        println!(
            "phase three: radius {:.4e} -> {:.4e} m, period {:.1} days (Kepler at 0.3 AU ~ 61)",
            r3,
            after[0].hypot(after[1]),
            2.0 * PI * r3 / v_circ / 86400.0
        );
        cosmos_world_destroy(w3);
    }
}"##;

/// Eight solar-system simulations — migrated from the README.
///
/// Prose lives in `i18n/locales/*.ftl`; code lives in the constants above so a
/// snippet can never be mangled by the i18n pipeline.
pub fn SolarTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-solar", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("sol-tag") } }
                h1 { class: "page-title", { t!("sol-title") } }
                p { class: "page-desc", { t!("sol-desc") } }
            }
            div { class: "page-index", "T·25" }
        }

            div { class: "section-card",
                p { class: "p-lead", { t!("sol-s1-p1") } }
                p { class: "p-muted", { t!("sol-s1-p2") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(SOL_S1_C3) } } }
                }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("sol-s2-title") } }
                p { class: "p-lead", { t!("sol-s2-p1") } }
                ol { class: "ol-plain",
                    li { { t!("sol-s2-ol2-1") } }
                    li { { t!("sol-s2-ol2-2") } }
                    li { { t!("sol-s2-ol2-3") } }
                    li { { t!("sol-s2-ol2-4") } }
                }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(SOL_S2_C3) } } }
                }
                p { class: "p-muted", { t!("sol-s2-p4") } }
                p { class: "p-muted", { t!("sol-s2-p5") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("sol-s3-title") } }
                p { class: "p-lead", { t!("sol-s3-p1") } }
                ol { class: "ol-plain",
                    li { { t!("sol-s3-ol2-1") } }
                    li { { t!("sol-s3-ol2-2") } }
                    li { { t!("sol-s3-ol2-3") } }
                    li { { t!("sol-s3-ol2-4") } }
                }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(SOL_S3_C3) } } }
                }
                p { class: "p-muted", { t!("sol-s3-p4") } }
                p { class: "p-muted", { t!("sol-s3-p5") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("sol-s4-title") } }
                p { class: "p-lead", { t!("sol-s4-p1") } }
                ol { class: "ol-plain",
                    li { { t!("sol-s4-ol2-1") } }
                    li { { t!("sol-s4-ol2-2") } }
                    li { { t!("sol-s4-ol2-3") } }
                    li { { t!("sol-s4-ol2-4") } }
                    li { { t!("sol-s4-ol2-5") } }
                }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(SOL_S4_C3) } } }
                }
                p { class: "p-muted", { t!("sol-s4-p4") } }
                p { class: "p-muted", { t!("sol-s4-p5") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("sol-s5-title") } }
                p { class: "p-lead", { t!("sol-s5-p1") } }
                ol { class: "ol-plain",
                    li { { t!("sol-s5-ol2-1") } }
                    li { { t!("sol-s5-ol2-2") } }
                    li { { t!("sol-s5-ol2-3") } }
                    li { { t!("sol-s5-ol2-4") } }
                }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(SOL_S5_C3) } } }
                }
                p { class: "p-muted", { t!("sol-s5-p4") } }
                p { class: "p-muted", { t!("sol-s5-p5") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("sol-s6-title") } }
                p { class: "p-lead", { t!("sol-s6-p1") } }
                ol { class: "ol-plain",
                    li { { t!("sol-s6-ol2-1") } }
                    li { { t!("sol-s6-ol2-2") } }
                    li { { t!("sol-s6-ol2-3") } }
                    li { { t!("sol-s6-ol2-4") } }
                }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(SOL_S6_C3) } } }
                }
                p { class: "p-muted", { t!("sol-s6-p4") } }
                p { class: "p-muted", { t!("sol-s6-p5") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("sol-s7-title") } }
                p { class: "p-lead", { t!("sol-s7-p1") } }
                ol { class: "ol-plain",
                    li { { t!("sol-s7-ol2-1") } }
                    li { { t!("sol-s7-ol2-2") } }
                    li { { t!("sol-s7-ol2-3") } }
                    li { { t!("sol-s7-ol2-4") } }
                    li { { t!("sol-s7-ol2-5") } }
                }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(SOL_S7_C3) } } }
                }
                p { class: "p-muted", { t!("sol-s7-p4") } }
                p { class: "p-muted", { t!("sol-s7-p5") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("sol-s8-title") } }
                p { class: "p-lead", { t!("sol-s8-p1") } }
                ol { class: "ol-plain",
                    li { { t!("sol-s8-ol2-1") } }
                    li { { t!("sol-s8-ol2-2") } }
                    li { { t!("sol-s8-ol2-3") } }
                    li { { t!("sol-s8-ol2-4") } }
                    li { { t!("sol-s8-ol2-5") } }
                }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(SOL_S8_C3) } } }
                }
                p { class: "p-muted", { t!("sol-s8-p4") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("sol-s9-title") } }
                p { class: "p-lead", { t!("sol-s9-p1") } }
                p { class: "p-muted", { t!("sol-s9-p2") } }
                p { class: "p-muted", { t!("sol-s9-p3") } }
                ol { class: "ol-plain",
                    li { { t!("sol-s9-ol4-1") } }
                    li { { t!("sol-s9-ol4-2") } }
                    li { { t!("sol-s9-ol4-3") } }
                    li { { t!("sol-s9-ol4-4") } }
                    li { { t!("sol-s9-ol4-5") } }
                    li { { t!("sol-s9-ol4-6") } }
                }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(SOL_S9_C5_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(SOL_S9_C5) } } }
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(SOL_S9_C5_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(SOL_S9_C5_RUST) } } }
                }
                p { class: "p-muted", { t!("sol-s9-p6") } }
                p { class: "p-muted", { t!("sol-s9-p7") } }
                h3 { class: "step-title", { t!("sol-s9-h4-8") } }
                p { class: "p-muted", { t!("sol-s9-p9") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("sol-s9-t10-h1") } }
                            th { { t!("sol-s9-t10-h2") } }
                            th { { t!("sol-s9-t10-h3") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("sol-s9-t10-r1c1") } }
                                td { { t!("sol-s9-t10-r1c2") } }
                                td { { t!("sol-s9-t10-r1c3") } }
                            }
                            tr {
                                td { { t!("sol-s9-t10-r2c1") } }
                                td { { t!("sol-s9-t10-r2c2") } }
                                td { { t!("sol-s9-t10-r2c3") } }
                            }
                            tr {
                                td { { t!("sol-s9-t10-r3c1") } }
                                td { { t!("sol-s9-t10-r3c2") } }
                                td { { t!("sol-s9-t10-r3c3") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("sol-s9-p11") } }
                h3 { class: "step-title", { t!("sol-s9-h4-12") } }
                p { class: "p-muted", { t!("sol-s9-p13") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("sol-s9-t14-h1") } }
                            th { { t!("sol-s9-t14-h2") } }
                            th { { t!("sol-s9-t14-h3") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("sol-s9-t14-r1c1") } }
                                td { { t!("sol-s9-t14-r1c2") } }
                                td { { t!("sol-s9-t14-r1c3") } }
                            }
                            tr {
                                td { { t!("sol-s9-t14-r2c1") } }
                                td { { t!("sol-s9-t14-r2c2") } }
                                td { { t!("sol-s9-t14-r2c3") } }
                            }
                            tr {
                                td { { t!("sol-s9-t14-r3c1") } }
                                td { { t!("sol-s9-t14-r3c2") } }
                                td { { t!("sol-s9-t14-r3c3") } }
                            }
                            tr {
                                td { { t!("sol-s9-t14-r4c1") } }
                                td { { t!("sol-s9-t14-r4c2") } }
                                td { { t!("sol-s9-t14-r4c3") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("sol-s9-p15") } }
                p { class: "p-muted", { t!("sol-s9-p16") } }
            }

        }
    }
}
