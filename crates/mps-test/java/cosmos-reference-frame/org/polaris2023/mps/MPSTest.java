package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.math.BigInteger;
import java.lang.foreign.MemorySegment;

import static java.lang.foreign.ValueLayout.JAVA_DOUBLE;
import static java.lang.foreign.ValueLayout.JAVA_INT;
import static java.lang.foreign.ValueLayout.JAVA_LONG;
import static org.polaris2023.mps.MPSNative.*;

/** Program half of the cosmos-reference-frame JNI smoke fixture: frame graph, domains, archives and recording. */
public final class MPSTest {
    // 状态码（与 cosmos.h 的 COSMOS_FRAME_* 逐值一致）。
    private static final int FRAME_OK = 0;
    private static final int FRAME_UNKNOWN_FRAME = 1001;
    private static final int FRAME_NON_FINITE = 1004;
    private static final int FRAME_DIFFERENT_ROOT = 1006;
    private static final int FRAME_NESTED_ROTATION = 1008;
    private static final int FRAME_LEVEL_OUT_OF_ORDER = 1009;
    private static final int FRAME_SECTOR_OUT_OF_RANGE = 1010;
    private static final int FRAME_ARCHIVE_PATH = 1013;

    private static void check(boolean condition, String message) {
        if (!condition) throw new AssertionError(message);
    }

    /**
     * 把一个 {@link BigInteger} 写成**定长 16 字节大端二进制补码**。
     *
     * <p>为什么需要这一步：{@code BigInteger.toByteArray()} 返回的是**最小长度**
     * 大端补码——可能是 17 字节（最高位为 1 时要补一个 0x00 符号字节），也可能是
     * 1 字节。而 ABI 约定是固定的 16 字节，所以这里按符号做补位/截断。
     *
     * <p>反方向（读）不需要任何处理：{@code new BigInteger(byte[16])} 直接就是对
     * 应的整数，因为 Rust 侧的 {@code i128::to_be_bytes()} 恰好就是大端补码。
     */
    private static byte[] toFixed16(BigInteger value) {
        return toFixedN(value, 16);
    }

    /** 从 48 字节缓冲里读第 {@code component} 个分量（0=x, 1=y, 2=z）。 */
    private static BigInteger from16(byte[] bytes, int component) {
        return fromN(bytes, component, 16);
    }

    /** 宇宙域用 32 字节分量（256 位）：同一套补位/截断规则。 */
    private static byte[] toFixed32(BigInteger value) {
        return toFixedN(value, 32);
    }

    /** 从 96 字节缓冲里读第 {@code component} 个分量（每分量 32 字节）。 */
    private static BigInteger from32(byte[] bytes, int component) {
        return fromN(bytes, component, 32);
    }

    /**
     * 把 {@link BigInteger} 写成**定长 {@code width} 字节大端二进制补码**。
     *
     * <p>宽度是调用方给的不是常量：星域用 16（i128），宇宙域用 32（BigInt 的
     * 256 位编码）。两种宽度共用同一套「按符号补位 + 右对齐截断」规则，所以只
     * 需要这一个实现——两份几乎相同的代码迟早会漂移。
     */
    private static byte[] toFixedN(BigInteger value, int width) {
        byte[] raw = value.toByteArray();
        byte[] out = new byte[width];
        java.util.Arrays.fill(out, (byte) (value.signum() < 0 ? 0xFF : 0x00));
        int n = Math.min(raw.length, width);
        System.arraycopy(raw, raw.length - n, out, width - n, n);
        return out;
    }

    /** 从 {@code bytes} 里读第 {@code component} 个 {@code width} 字节分量。 */
    private static BigInteger fromN(byte[] bytes, int component, int width) {
        byte[] slice = new byte[width];
        System.arraycopy(bytes, component * width, slice, 0, width);
        return new BigInteger(slice);
    }

    /** 读第 {@code index} 个 f64 槽（blob 按 8 字节一个 double 布局）。 */
    private static double slot(MemorySegment segment, long index) {
        return segment.get(JAVA_DOUBLE, 8L * index);
    }

    public static void main(String[] args) {
        System.load(args[0]);
        // orbitIntegration = 0（RapierForce 之外的显式路径；P2 用 Verlet）。
        // 0 = RapierForce 会拒绝帧作用域，fixture 里要的是 Verlet 的默认值，
        // 故这里显式传 1。
        long world = cosmosWorldCreate(1.0, 4, 0, 1, 1, 0.0);
        check(world != 0, "cosmos world creation failed");
        try (Arena arena = Arena.ofConfined()) {
            MemorySegment xyz = arena.allocate(8 * 3, 8);
            MemorySegment translation = arena.allocate(8 * 3, 8);

            // ── 帧图：根 → 星系(1e26) → 恒星(1e16) ──────────────────────
            int root = cosmosFrameAddRoot(world);
            check(root == 1, "first root frame must be 1 (0 is the failure sentinel), got " + root);
            check(cosmosWorldFrameCount(world) == 1, "frame count after one root");

            int galaxy = cosmosFrameAddChild(world, root, 1.0e26, 0, 0);
            check(galaxy == 2, "child frame id");
            int star = cosmosFrameAddChild(world, galaxy, 1.0e16, 0, 0);
            check(star == 3, "grandchild frame id");
            check(cosmosWorldFrameCount(world) == 3, "frame count after three frames");

            // 非有限偏移被拒绝（0 = 失败哨兵）。
            check(cosmosFrameAddChild(world, root, Double.NaN, 0, 0) == 0,
                    "NaN frame origin must be rejected");
            // 伪造的父帧 id → UNKNOWN_FRAME 状态码。
            check(cosmosFrameAddChild(world, 9999, 1.0, 0, 0) == FRAME_UNKNOWN_FRAME,
                    "bogus parent must report UNKNOWN_FRAME");

            // ── 帧作用域：把飞船放进恒星帧，帧内坐标 7e6 ────────────────
            long builder = cosmosSatelliteBuilder(1000.0, 0, 0, 0, 0, 7.5e3, 0, 0.1);
            check(builder != 0, "builder failed");
            long ship = cosmosWorldInsertBody(world, builder);
            check(ship != 0, "body insert failed");

            check(cosmosBodyFrameId(world, ship) == 0, "fresh body has no frame");
            check(cosmosWorldFramedBodyCount(world) == 0, "no framed bodies yet");

            check(cosmosBodyAssignFrameLocal(world, ship, star, 7.0e6, 0, 0) == FRAME_OK,
                    "assign frame local");
            check(cosmosBodyFrameId(world, ship) == star, "body frame id");
            check(cosmosWorldFramedBodyCount(world) == 1, "one framed body");

            // 帧内坐标：返回 1，值是 7e6。
            check(cosmosBodyFrameLocalOut(world, ship, xyz.address()) == 1,
                    "framed body must report frame-local coordinates");
            check(slot(xyz, 0) == 7.0e6, "frame-local x must survive exactly, got " + slot(xyz, 0));

            // 根帧缓存视图：1e26 + 1e16 处，7e6 被完全吸收。
            check(cosmosBodyTranslationOut(world, ship, translation.address()) == 1,
                    "translation read");
            check(slot(translation, 0) == 1.0e26 + 1.0e16,
                    "root view absorbs the 7000 km offset, got " + slot(translation, 0));

            // 步进：帧内坐标必须真的动了（这才是多尺度可用的证据）。
            // 本 fixture 不注册天体源，所以是纯速度漂移——这恰好把「帧内积分
            // 通路确实在跑」与「引力是否正确」两件事解耦；后者由 Rust 侧
            // `frame_scope.rs` 的 `framed_trajectory_is_bit_identical_to_root_equivalent`
            // 逐位钉住。
            check(cosmosBodyFrameLocalOut(world, ship, xyz.address()) == 1, "pre-step read");
            double localBefore = slot(xyz, 1);
            check(cosmosWorldStep(world, 1.0) > 0, "step must advance");
            check(cosmosBodyFrameLocalOut(world, ship, xyz.address()) == 1, "post-step read");
            double localAfter = slot(xyz, 1);
            check(localAfter - localBefore > 1.0,
                    "frame-local y must drift under velocity 7.5e3 m/s, "
                            + localBefore + " -> " + localAfter);

            // ── 跨树：另一棵树的体与它没有公共坐标 ───────────────────────
            int otherRoot = cosmosFrameAddRoot(world);
            check(otherRoot == 4, "second root id");
            long other = cosmosWorldInsertBody(world,
                    cosmosSatelliteBuilder(1000.0, 0, 0, 0, 0, 0, 0, 0.1));
            check(cosmosBodyAssignFrameLocal(world, other, otherRoot, 0, 0, 0) == FRAME_OK,
                    "assign second root");
            check(cosmosSeparationBetweenBodies(world, other, ship, xyz.address())
                            == FRAME_DIFFERENT_ROOT,
                    "separate roots have no common coordinates");

            // 同树两体（都划到恒星帧）的位移是帧内差值。
            long mate = cosmosWorldInsertBody(world,
                    cosmosSatelliteBuilder(1000.0, 0, 0, 0, 0, 0, 0, 0.1));
            check(cosmosBodyAssignFrameLocal(world, mate, star, 7.0e6 + 100.0, 0, 0) == FRAME_OK,
                    "assign mate");
            check(cosmosSeparationBetweenBodies(world, mate, ship, xyz.address()) == FRAME_OK,
                    "same-frame separation");
            check(slot(xyz, 0) == 100.0, "same-frame separation is the local difference");

            // ── 取消帧作用域回到根帧路径 ────────────────────────────────
            check(cosmosBodyDetachFrame(world, ship) == 1, "detach must succeed once");
            check(cosmosBodyDetachFrame(world, ship) == 0, "detach twice returns 0");
            check(cosmosBodyFrameId(world, ship) == 0, "detached body has no frame");
            check(cosmosWorldFramedBodyCount(world) == 2, "two framed bodies remain (other + mate)");

            // 帧内坐标非有限 → NON_FINITE 状态码。
            check(cosmosBodyAssignFrameLocal(world, ship, star, Double.POSITIVE_INFINITY, 0, 0)
                            == FRAME_NON_FINITE,
                    "infinite frame-local position must be rejected");

            // ── 转动帧（ADR-0051）：科氏 + 离心 ─────────────────────────
            // 行星固连系：绕 +z 以 1 rad/s 转。
            int spin = cosmosFrameAddChildSpinning(world, root, 6.4e6, 0, 0, 0, 0, 1.0);
            check(spin > 0, "spinning frame creation");
            check(cosmosFrameAngularVelocityOut(world, spin, xyz.address()) == 1,
                    "read spinning frame omega");
            check(slot(xyz, 2) == 1.0, "omega_z = 1 rad/s");

            long spun = cosmosWorldInsertBody(world,
                    cosmosSatelliteBuilder(1000.0, 0, 0, 0, 0, 0, 0, 0.1));
            check(cosmosBodyAssignFrameLocal(world, spun, spin, 1.0, 0, 0) == FRAME_OK,
                    "assign into spinning frame");
            // 静止在 +x、ω 沿 +z：离心力沿 +x 推出。
            check(cosmosWorldStep(world, 0.01) > 0, "step spinning frame");
            check(cosmosBodyFrameLocalOut(world, spun, xyz.address()) == 1, "read spun local");
            check(slot(xyz, 0) > 1.0,
                    "centrifugal force pushes +x, got x = " + slot(xyz, 0));

            // 停转后离心力消失：位置不再加速外扩。
            check(cosmosFrameSetAngularVelocity(world, spin, 0, 0, 0) == FRAME_OK, "stop spin");
            check(cosmosFrameAngularVelocityOut(world, spin, xyz.address()) == 1, "read after stop");
            check(slot(xyz, 2) == 0.0, "omega cleared");

            // 嵌套转动必须被拒（祖先在转）。
            int nested = cosmosFrameAddChild(world, spin, 1e5, 0, 0);
            check(nested > 0, "nested frame creation");
            long inner = cosmosWorldInsertBody(world,
                    cosmosSatelliteBuilder(1000.0, 0, 0, 0, 0, 0, 0, 0.1));
            // 先把 spin 转回去，让嵌套检查真的被触发。
            check(cosmosFrameSetAngularVelocity(world, spin, 0, 0, 1.0) == FRAME_OK, "restore spin");
            check(cosmosBodyAssignFrameLocal(world, inner, nested, 0, 0, 0)
                            == FRAME_NESTED_ROTATION,
                    "nested rotation must be rejected");

            // ── 标准层级 + 多星标定点 + 彗星捕获（ADR-0054）──────────────
            // 用一棵独立的第二根树，避免与上面的测试互相污染。
            int uni = cosmosFrameAddRoot(world);
            check(cosmosFrameLevel(world, uni) == -1, "root created via plain add_root has no level");

            // 层级链：星系 → 星域 → 标定点 → 恒星（level 2..5，宇宙域占 1）。
            int gal = cosmosFrameAddChildLeveled(world, uni, 1.0e26, 0, 0, 2);
            check(gal > 0 && cosmosFrameLevel(world, gal) == 2, "galaxy level");
            int sec = cosmosFrameAddChildLeveled(world, gal, 1.0e22, 0, 0, 3);
            check(cosmosFrameLevel(world, sec) == 3, "sector level");
            int bary = cosmosFrameAddChildLeveled(world, sec, 1.0e19, 0, 0, 4);
            check(cosmosFrameLevel(world, bary) == 4, "barycenter level");

            // ── 帧名（ADR-0056 §7）────────────────────────────────────
            // 名字让宿主把帧号认成现实天体，也是域存档里「星系名/星域名」的唯一来源。
            // 没设过 → null。
            check(cosmosFrameName(world, gal) == null, "unnamed frame reads null");
            check(cosmosFrameSetName(world, gal, "银河系") == FRAME_OK, "set galaxy name");
            check("银河系".equals(cosmosFrameName(world, gal)),
                    "galaxy name roundtrip, got " + cosmosFrameName(world, gal));
            check(cosmosFrameSetName(world, sec, "猎户臂 0 号星域") == FRAME_OK, "set sector name");
            check("猎户臂 0 号星域".equals(cosmosFrameName(world, sec)),
                    "multi-byte sector name roundtrip");
            // null 与空串都是「清除」，清除后读回 null。
            check(cosmosFrameSetName(world, bary, "临时") == FRAME_OK, "set temp name");
            check(cosmosFrameSetName(world, bary, (String) null) == FRAME_OK, "clear via null");
            check(cosmosFrameName(world, bary) == null, "cleared name reads null");
            check(cosmosFrameSetName(world, bary, "") == FRAME_OK, "clear via empty string");
            check(cosmosFrameName(world, bary) == null, "empty string is also cleared");
            check(cosmosFrameSetName(world, 9999, "x") == FRAME_UNKNOWN_FRAME,
                    "naming a missing frame must fail");

            // 反序被拒：在标定点（4）下建星系（2）。
            check(cosmosFrameAddChildLeveled(world, bary, 1.0, 0, 0, 2)
                            == FRAME_LEVEL_OUT_OF_ORDER,
                    "level must increase strictly");

            // 多恒星标定点：等质量双星 → 质心在中点 1e11。
            MemorySegment members = arena.allocate(8 * 8, 8);
            members.set(JAVA_DOUBLE, 0, 0.0);
            members.set(JAVA_DOUBLE, 8, 0.0);
            members.set(JAVA_DOUBLE, 16, 0.0);
            members.set(JAVA_DOUBLE, 24, 1.0e30);
            members.set(JAVA_DOUBLE, 32, 2.0e11);
            members.set(JAVA_DOUBLE, 40, 0.0);
            members.set(JAVA_DOUBLE, 48, 0.0);
            members.set(JAVA_DOUBLE, 56, 1.0e30);
            check(cosmosFrameSetBarycenter(world, bary, members.address(), 2) == FRAME_OK,
                    "barycenter from two equal masses");

            int starA = cosmosFrameAddChildLeveled(world, bary, 0, 0, 0, 5);
            int starB = cosmosFrameAddChildLeveled(world, bary, 2.0e11, 0, 0, 5);
            check(starA > 0 && starB > 0, "two stars under the barycenter");

            // 恒星-行星：把一颗彗星从恒星系「捕获」到行星系。
            int planet = cosmosFrameAddChildLeveled(world, starA, 1.5e11, 0, 0, 6);
            check(cosmosFrameLevel(world, planet) == 6, "planet level");

            long comet = cosmosWorldInsertBody(world,
                    cosmosSatelliteBuilder(1000.0, 0, 0, 0, 0, 0, 0, 0.1));
            check(cosmosBodyAssignFrameLocal(world, comet, starA, 1.5e11 + 1.0e7, 0, 0) == FRAME_OK,
                    "comet starts heliocentric");
            check(cosmosBodyFrameId(world, comet) == starA, "comet in star frame");

            check(cosmosBodyReparentFrame(world, comet, planet) == FRAME_OK, "capture the comet");
            check(cosmosBodyFrameId(world, comet) == planet, "comet now planetocentric");
            check(cosmosBodyFrameLocalOut(world, comet, xyz.address()) == 1, "read captured local");
            check(slot(xyz, 0) == 1.0e7,
                    "captured coordinate is planet-relative, got " + slot(xyz, 0));

            // 逃逸回恒星系，坐标还原。
            check(cosmosBodyReparentFrame(world, comet, starA) == FRAME_OK, "comet escapes");
            check(cosmosBodyFrameLocalOut(world, comet, xyz.address()) == 1, "read escaped local");
            check(slot(xyz, 0) == 1.5e11 + 1.0e7, "escape restores heliocentric coordinate");

            // 跨根重挂必须拒绝（另一棵树没有公共坐标）。
            int alien = cosmosFrameAddRoot(world);
            check(cosmosBodyReparentFrame(world, comet, alien) == FRAME_DIFFERENT_ROOT,
                    "cross-root reparent must be rejected");

            // ── 宇宙域：BigInt 格点 + 加载/卸载（ADR-0056）───────────────
            // 索引是 num_bigint::BigInt（无界），跨语言走 96 字节
            // （3 × 32 字节大端补码）→ Java 的 BigInteger。
            check(cosmosDomainComponentBytes() == 32, "domain component is 32 bytes");
            check(cosmosDomainIndexBytes() == 96, "domain index is 3 × 32 = 96 bytes");
            check(cosmosDomainDefaultEdgeExp() == 80, "default domain edge is 2^80 m");

            int uniDom = cosmosFrameAddRoot(world);
            byte[] domIdx = new byte[96];
            // 一个「大」索引：2^200，用来证明 BigInt 而非 i128/i64。
            System.arraycopy(toFixed32(BigInteger.ONE.shiftLeft(200)), 0, domIdx, 0, 32);
            System.arraycopy(toFixed32(BigInteger.valueOf(-2)), 0, domIdx, 32, 32);
            System.arraycopy(toFixed32(BigInteger.valueOf(7)), 0, domIdx, 64, 32);
            int domFrame = cosmosFrameAddDomain(world, uniDom, 80, domIdx);
            check(domFrame > 0, "domain frame creation");
            check(cosmosFrameLevel(world, domFrame) == 1, "domain level is 1");

            byte[] domOut = new byte[96];
            MemorySegment domEdge = arena.allocate(8, 8);
            check(cosmosFrameDomainOut(world, domFrame, domOut, domEdge.address()) == 1,
                    "read domain index");
            check(from32(domOut, 0).equals(BigInteger.ONE.shiftLeft(200)),
                    "domain x survives as BigInt (2^200)");
            check(from32(domOut, 1).equals(BigInteger.valueOf(-2)), "domain y is negative");
            check(from32(domOut, 2).equals(BigInteger.valueOf(7)), "domain z");
            check(domEdge.get(JAVA_INT, 0) == 80, "domain edge exponent");

            // 非域帧返回 0。
            check(cosmosFrameDomainOut(world, uniDom, domOut, domEdge.address()) == 0,
                    "a plain root is not a domain");

            // 世界坐标 → 域归属：原点在 0 号域。
            check(cosmosWorldDomainOf(world, 0.0, 0.0, 0.0, domOut) == 1, "domain_of at origin");
            check(from32(domOut, 0).signum() == 0 && from32(domOut, 1).signum() == 0
                            && from32(domOut, 2).signum() == 0,
                    "origin belongs to domain (0,0,0)");

            // 生命周期：登记 → 卸载 → 加载。
            check(cosmosDomainRegister(world, domFrame) == FRAME_OK, "register domain");
            check(cosmosDomainIsLoaded(world, domFrame) == 1, "registered domain is loaded");
            check(cosmosDomainLoadedCount(world) == 1, "one loaded domain");
            check(cosmosDomainUnload(world, domFrame) == FRAME_OK, "unload domain");
            check(cosmosDomainIsLoaded(world, domFrame) == 0, "domain is now unloaded");
            check(cosmosDomainUnloadedCount(world) == 1, "one unloaded domain");
            check(cosmosDomainLoad(world, domFrame) == FRAME_OK, "reload domain");
            check(cosmosDomainIsLoaded(world, domFrame) == 1, "domain is loaded again");

            // 未登记的帧：is_loaded 返回 -1（不是域）。
            check(cosmosDomainIsLoaded(world, uniDom) == -1, "plain root is not a registered domain");

            // 给域子树起名：这些名字必须**随档往返**（ADR-0056 §7）。
            // 这是「存档包括星系名/星域名」这条要求的端到端守门。
            int domGal = cosmosFrameAddChildLeveled(world, domFrame, 1.0e22, 0, 0, 2);
            check(domGal > 0, "galaxy inside domain");
            check(cosmosFrameSetName(world, domFrame, "本星系群") == FRAME_OK, "name the domain");
            check(cosmosFrameSetName(world, domGal, "银河系") == FRAME_OK, "name the galaxy");
            int domSec = cosmosFrameAddChildLeveled(world, domGal, 1.0e19, 0, 0, 3);
            check(cosmosFrameSetName(world, domSec, "猎户臂 0 号星域") == FRAME_OK,
                    "name the sector");

            // ── 文件存档（ADR-0056 §7）─────────────────────────────────
            // 目录由调用方给；文件名由域索引确定性推出。写到 CWD 下的 target/，
            // 因为系统临时目录在受限环境里可能不可写。
            // **绝对文件路径**：宿主自己定文件名，相对路径会被拒（1013）。
            java.nio.file.Path dir = java.nio.file.Paths
                    .get("target", "java_domain_archive")
                    .toAbsolutePath();
            java.nio.file.Path archive = dir.resolve("domain-80.mpsdom");
            byte[] pathBytes = archive.toString().getBytes(java.nio.charset.StandardCharsets.UTF_8);

            // 相对路径必须被拒，且不改变状态。
            byte[] relative = java.nio.file.Paths.get("target", "rel.mpsdom").toString()
                    .getBytes(java.nio.charset.StandardCharsets.UTF_8);
            check(cosmosDomainArchive(world, domFrame, relative) == FRAME_ARCHIVE_PATH,
                    "relative storage path must be rejected");
            check(cosmosDomainIsLoaded(world, domFrame) == 1,
                    "a rejected path must not unload the domain");

            check(cosmosDomainArchive(world, domFrame, pathBytes) == FRAME_OK, "archive domain");
            check(cosmosDomainIsLoaded(world, domFrame) == 0, "archive unloads the domain");
            // 文件名由索引推出（这里 x = 2^200，很长的十进制串），所以只断言
            // 「目录下有一个 .mpsdom」而不硬编码名字——硬编码会把索引格式锁死。
            boolean anyArchive = false;
            java.io.File[] listed = dir.toFile().listFiles();
            if (listed != null) {
                for (java.io.File f : listed) {
                    if (f.getName().endsWith(".mpsdom")) {
                        anyArchive = true;
                        break;
                    }
                }
            }
            check(anyArchive, "the archive file exists under " + dir);

            check(cosmosDomainRestore(world, domFrame, pathBytes) == FRAME_OK, "restore domain");
            check(cosmosDomainIsLoaded(world, domFrame) == 1, "restore loads the domain");

            // ── v5 录制的宇宙域段（ADR-0056 §7）──────────────────────
            // 不导出这一段就等于录出来的帧丢掉域归属——动力学仍逐位一致，
            // 所以不会让任何数值断言变红，只能靠显式身份检查。
            check(cosmosFrameDomainSlots() == 27, "domain entry is 27 f64 slots");
            check(debugRecordingDomainSlots() == 27, "recording domain entry is 27 slots");
            int domainItems = cosmosWorldExportFrameDomains(world, 0L, 0);
            check(domainItems >= 1, "the world has at least one domain entry to export");
            MemorySegment domBuf = arena.allocate((long) domainItems * 27 * 8, 16);
            check(cosmosWorldExportFrameDomains(world, domBuf.address(), domainItems) == FRAME_OK,
                    "export the domain section");
            // 快捷路径补丁：从同一段槽恢复域归属，必须成功。
            // 不调这条不会报错——回放出来的世界只是丢掉域归属，动力学仍逐位一致。
            check(cosmosWorldRestoreFrameDomains(world, domBuf.address(), domainItems)
                            == FRAME_OK,
                    "restore domain identity from the bare section");
            // 第 0 项：[帧 id, edge_exp+1, 有索引, 24 个 32 位半肢]。
            check(domBuf.get(JAVA_LONG, 0) > 0, "domain frame id is 1-based");
            check(domBuf.get(JAVA_DOUBLE, 8) == 81.0, "edge_exp 80 is encoded as 81");
            check(domBuf.get(JAVA_DOUBLE, 16) == 1.0, "the entry carries an index");
            // 半肢都必须是非负小整数（不能是 NaN/Inf——那正是不能用 from_bits 的理由）。
            for (int i = 0; i < 24; i++) {
                double half = domBuf.get(JAVA_DOUBLE, 24 + (long) i * 8);
                check(half >= 0.0 && half <= 4294967295.0 && half == Math.floor(half),
                        "domain half " + i + " must be an exact u32, got " + half);
            }
            // 负索引的补码以 0xFF 开头；若用 f64::from_bits 打包会变成 NaN。
            check(!Double.isNaN(domBuf.get(JAVA_DOUBLE, 24)),
                    "packing the index must never produce NaN");

            // ── 世界级快照（ADR-0058）────────────────────────────────
            // 这条与会话级的 cosmosDomainArchive 的区别：它连**体的定义**一起存，
            // 所以「存盘 → 进程退出 → 新进程读回 → 继续跑」成立。
            java.nio.file.Path worldPath = dir.resolve("world.mpsworld");
            byte[] worldBytes = worldPath.toString()
                    .getBytes(java.nio.charset.StandardCharsets.UTF_8);
            check(cosmosWorldSave(world, worldBytes) == FRAME_OK, "save world snapshot");
            check(java.nio.file.Files.isRegularFile(worldPath),
                    "the world snapshot file exists at " + worldPath);
            check(cosmosWorldLoad(world, worldBytes) == FRAME_OK, "cold-start the world");
            check(cosmosWorldFrameCount(world) > 0, "frames were rebuilt");
            check(cosmosDomainIsLoaded(world, domFrame) == 1,
                    "a registered domain still resolves after a cold start");
            check(cosmosWorldFramedBodyCount(world) > 0, "framed bodies were rebuilt");

            // 名字随档往返：整棵子树的拓扑/层级/名字都从文件里重建出来了
            // （恢复不要求帧事先存在——归档是自包含的）。
            check("本星系群".equals(cosmosFrameName(world, domFrame)),
                    "domain name survives the archive, got " + cosmosFrameName(world, domFrame));
            check("银河系".equals(cosmosFrameName(world, domGal)),
                    "galaxy name survives the archive, got " + cosmosFrameName(world, domGal));
            check("猎户臂 0 号星域".equals(cosmosFrameName(world, domSec)),
                    "sector name survives the archive, got " + cosmosFrameName(world, domSec));
            check(cosmosFrameLevel(world, domGal) == 2, "galaxy level survives the archive");
            check(cosmosFrameLevel(world, domSec) == 3, "sector level survives the archive");

            // 再读一次同一个档：幂等。
            check(cosmosDomainArchive(world, domFrame, pathBytes) == FRAME_OK, "re-archive");
            check(cosmosDomainRestore(world, domFrame, pathBytes) == FRAME_OK, "re-restore");

            // ── 宇宙时间戳 + 读档补算（ADR-0057）────────────────────────
            check(cosmosWorldSetTime(world, 0L) == FRAME_OK, "set time to 0");
            check(cosmosWorldTime(world) == 0L, "time getter");
            // 时间戳是 i64 微秒：**任何**整数都是合法时刻（含负值 = 历元之前），
            // 所以这里没有「非法输入」分支——这正是换掉 f64 的收益之一。
            check(cosmosWorldSetTime(world, -1_000_000L) == FRAME_OK,
                    "negative epoch is legal");
            check(cosmosWorldTime(world) == -1_000_000L, "clock reads back exactly");
            check(cosmosWorldSetTime(world, 0L) == FRAME_OK, "back to 0");

            // 在 t=0 归档，把时钟拨到 3 s，再读档：缺口必须是 3e6 µs。
            check(cosmosDomainArchive(world, domFrame, pathBytes) == FRAME_OK, "archive at t=0");
            check(cosmosWorldSetTime(world, 3_000_000L) == FRAME_OK, "advance clock to 3 s");
            check(cosmosWorldTime(world) == 3_000_000L, "clock advanced");
            MemorySegment stepsOut = arena.allocate(8, 8);
            MemorySegment gapOut = arena.allocate(8, 8);
            check(cosmosDomainRestoreCatchUp(world, domFrame, pathBytes,
                            stepsOut.address(), gapOut.address()) == FRAME_OK,
                    "restore with catch-up");
            check(gapOut.get(JAVA_LONG, 0) == 3_000_000L,
                    "gap must be 3e6 µs, got " + gapOut.get(JAVA_LONG, 0));
            check(cosmosWorldTime(world) == 3_000_000L,
                    "catch-up consumes backlog; it must not advance the clock");

            // ── 预置天体目录：邻近恒星 + 系外行星（ADR-0059）──────────────
            // 复用已有的银河系帧（gal 非零），避免建出第二个银河系。
            int starCount = cosmosWorldBuildNearbyStars(world, gal);
            check(starCount == 30, "30 catalogued nearby stars, got " + starCount);
            // 恒星帧按名字可查。
            long proxima = cosmosFrameByName(world, "Proxima Centauri".getBytes(java.nio.charset.StandardCharsets.UTF_8));
            check(proxima > 0, "Proxima Centauri frame must exist by name");
            // 全部注册引力源。
            int stellarSources = cosmosWorldRegisterStellarGravity(world, 0);
            check(stellarSources == 30, "30 stellar gravity sources, got " + stellarSources);
            // 只注册最近 1 颗时增量正好是 1。
            int oneMore = cosmosWorldRegisterStellarGravity(world, 1);
            check(oneMore == 1, "one nearest star registered, got " + oneMore);

            // 系外行星：11 颗根数齐全的，全部有质量 → 全部建帧且全部注册。
            int planets = cosmosWorldBuildExoplanets(world);
            check(planets == 11, "11 exoplanet frames, got " + planets);
            long trappistE = cosmosFrameByName(world, "TRAPPIST-1 e".getBytes(java.nio.charset.StandardCharsets.UTF_8));
            check(trappistE > 0, "TRAPPIST-1 e frame must exist by name");
            int planetSources = cosmosWorldRegisterExoplanetGravity(world);
            check(planetSources == 11, "11 exoplanet gravity sources, got " + planetSources);

            // 带帧源的 position 是**帧内**坐标（这里是 0），所以「根帧位置」必须
            // 靠专门的入口换算——直接读 position 会得到 0，那是错的口径。
            int celCount = cosmosWorldCelestialCount(world);
            check(celCount > 30, "catalogued sources are registered, got " + celCount);
            double[] celRoot = new double[3];
            check(cosmosWorldCelestialRootPosition(world, celCount - 1, celRoot) == FRAME_OK,
                    "root position of a framed source");
            double rootLen = Math.sqrt(celRoot[0] * celRoot[0] + celRoot[1] * celRoot[1]
                    + celRoot[2] * celRoot[2]);
            check(rootLen > 1.0e15,
                    "a catalogued star is light-years from the origin, got " + rootLen + " m");
            // 越界必须失败而不是写垃圾。
            check(cosmosWorldCelestialRootPosition(world, celCount, celRoot) != FRAME_OK,
                    "out-of-range celestial index must fail");


            // ── 星域 i128 均匀格点（ADR-0055）───────────────────────────
            // 索引是 i128；跨语言走 16 字节大端补码 → Java 的 BigInteger。
            check(cosmosSectorComponentBytes() == 16, "component is 16 bytes");
            check(cosmosSectorIndexBytes() == 48, "index is 3 × 16 = 48 bytes");

            // 边长 2^53 m ≈ 0.95 ly。负索引考验补码。
            byte[] idxBytes = new byte[48];
            System.arraycopy(toFixed16(BigInteger.valueOf(3)), 0, idxBytes, 0, 16);
            System.arraycopy(toFixed16(BigInteger.valueOf(-2)), 0, idxBytes, 16, 16);
            System.arraycopy(toFixed16(BigInteger.valueOf(7)), 0, idxBytes, 32, 16);
            int sectorIdx = cosmosFrameAddSector(world, gal, 53, idxBytes);
            check(sectorIdx > 0, "sector frame creation");
            check(cosmosFrameLevel(world, sectorIdx) == 3, "sector level is 3");

            byte[] idxOut = new byte[48];
            MemorySegment edgeOut = arena.allocate(8, 8);
            check(cosmosFrameSectorOut(world, sectorIdx, idxOut, edgeOut.address()) == 1,
                    "read sector index");
            check(from16(idxOut, 0).equals(BigInteger.valueOf(3)), "sector x index");
            check(from16(idxOut, 1).equals(BigInteger.valueOf(-2)), "sector y index");
            check(from16(idxOut, 2).equals(BigInteger.valueOf(7)), "sector z index");
            check(edgeOut.get(JAVA_INT, 0) == 53, "sector edge exponent");

            // 非星域帧返回 0。
            check(cosmosFrameSectorOut(world, gal, idxOut, edgeOut.address()) == 0,
                    "a galaxy frame is not a sector");

            // 归属精确：星系原点在 0 号星域。
            check(cosmosWorldSectorOf(world, 0.0, 0.0, 0.0, idxOut) == 1,
                    "sector_of at the origin");
            check(from16(idxOut, 0).signum() == 0 && from16(idxOut, 1).signum() == 0
                            && from16(idxOut, 2).signum() == 0,
                    "origin belongs to sector (0,0,0)");
            // 负坐标走 floor：-1 米属于 -1 号星域。
            check(cosmosWorldSectorOf(world, -1.0, -1.0, -1.0, idxOut) == 1,
                    "sector_of in the negative octant");
            check(from16(idxOut, 0).equals(BigInteger.valueOf(-1)),
                    "floor semantics on the negative side");

            // 精确半径 2^52 走 16 字节，Java 侧读成 BigInteger。
            byte[] maxBytes = new byte[16];
            check(cosmosSectorMaxIndexOut(maxBytes) == 1, "max index export");
            check(new BigInteger(maxBytes).equals(BigInteger.ONE.shiftLeft(52)),
                    "exact radius is 2^52, got " + new BigInteger(maxBytes));

            // 越界索引被拒（原点不再精确）：2^52 + 1。
            System.arraycopy(toFixed16(BigInteger.ONE.shiftLeft(52).add(BigInteger.ONE)),
                    0, idxBytes, 0, 16);
            System.arraycopy(toFixed16(BigInteger.ZERO), 0, idxBytes, 16, 16);
            System.arraycopy(toFixed16(BigInteger.ZERO), 0, idxBytes, 32, 16);
            check(cosmosFrameAddSector(world, gal, 53, idxBytes) == FRAME_SECTOR_OUT_OF_RANGE,
                    "sector index past 2^52 must be rejected");

            // ── 录制 v3 往返 + 读档续跑（ADR-0052 / ADR-0053）─────────────
            // 放在最后：前面已经改过帧图，这里验证「导出 → 恢复 → 再导出」
            // 逐字节相同，那是回放器最基本的性质（幂等且无损）。
            check(cosmosFrameScopeSlots() == 16, "scope slot count (v4 adds chunk metadata)");
            check(cosmosFrameAttachSlots() == 8, "attach slot count");

            int packedSizes = cosmosWorldExportFrameSlots(world, 0, 0, 0, 0);
            int scopeItems = (packedSizes >>> 16) & 0xFFFF;
            int attachItems = packedSizes & 0xFFFF;
            check(scopeItems > 0, "world has frames to export");
            check(attachItems > 0, "world has framed bodies to export");

            MemorySegment scopes = arena.allocate(8L * scopeItems * 16, 8);
            MemorySegment attaches = arena.allocate(8L * attachItems * 8, 8);
            check(cosmosWorldExportFrameSlots(world, scopes.address(), scopeItems,
                    attaches.address(), attachItems) == FRAME_OK, "export frame slots");

            // 恢复到自己身上（幂等）：状态不该变，再导出必须逐字节相同。
            check(cosmosWorldRestoreFrameSlots(world, scopes.address(), scopeItems,
                    attaches.address(), attachItems) == FRAME_OK, "restore frame slots");

            MemorySegment scopes2 = arena.allocate(8L * scopeItems * 16, 8);
            MemorySegment attaches2 = arena.allocate(8L * attachItems * 8, 8);
            check(cosmosWorldExportFrameSlots(world, scopes2.address(), scopeItems,
                    attaches2.address(), attachItems) == FRAME_OK, "re-export frame slots");
            // 逐字节比较用 `MemorySegment.mismatch`（返回 -1 = 完全相同）。
            // 注意 `MemorySegment.equals` 是**引用**相等，不是内容比较——用它做这类
            // 断言永远为 false，是个假失败陷阱。
            long scopeBytes = 8L * scopeItems * 16;
            long attachBytes = 8L * attachItems * 8;
            check(MemorySegment.mismatch(scopes, 0, scopeBytes, scopes2, 0, scopeBytes) == -1,
                    "scope slots must round-trip byte-identically");
            check(MemorySegment.mismatch(attaches, 0, attachBytes, attaches2, 0, attachBytes) == -1,
                    "attach slots must round-trip byte-identically");

            // v4（ADR-0055）：区块元数据在 scope 槽 12..16 里，必须一起往返。
            // 找到一个带区块标记的 scope，记下它的索引；恢复后用该帧 id 直接查。
            boolean sawChunkInSlots = false;
            for (int s = 0; s < scopeItems; s++) {
                long base = (long) s * 16;
                // 按**具体区块值**匹配，不能假设「第一个带标记的 scope 就是它」：
                // 预置天体目录（ADR-0059）会额外建出 30 个星域帧，每个都带区块标记。
                // 边长指数 53 → 槽 12 是 54。-2 是负数：补码语义在
                // 「i128 → f64 → i128」这条路上也必须成立。
                if (slot(scopes, base + 12) == 54.0
                        && slot(scopes, base + 13) == 3.0
                        && slot(scopes, base + 14) == -2.0
                        && slot(scopes, base + 15) == 7.0) {
                    sawChunkInSlots = true;
                    break;
                }
            }
            check(sawChunkInSlots, "the sector frame must carry chunk metadata in its scope slots");

            // 成功横幅放在**最后**：它必须由「全部断言都过了」来证明，而不是由
            // 「跑到一半没炸」来证明。此前它印在中间，后面 300 多行（域/存档/
            // 时间戳/录制）的失败会变成「先报 passed 再抛异常」。
            System.out.println("JNI cosmos reference-frame smoke test passed");
        } finally {
            cosmosWorldDestroy(world);
        }
    }
}
