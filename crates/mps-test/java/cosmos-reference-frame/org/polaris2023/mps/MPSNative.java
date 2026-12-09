package org.polaris2023.mps;

/**
 * JNI smoke fixture — 参考系图与帧作用域（ADR-0049 / ADR-0050）。
 *
 * 与同目录其它 fixture 一样是独立冒烟：{@code System.load} 加载 mps 库后依次
 * 断言 cosmos 的帧 API。要点：
 *
 * <ul>
 *   <li>帧 id 从 <b>1</b> 起（0 是失败哨兵，与 packed body handle 同一处理）；</li>
 *   <li>帧内坐标是<b>权威值</b>，`translation`（根帧缓存视图）在 1e26 m 处
 *       会把它整个吸收（该量级 ulp = 2.2e10 m）；</li>
 *   <li>{@code cosmosBodyAssignFrameLocal} 是唯一正确入口——从根帧坐标反推
 *       （{@code cosmos_body_assign_frame}）在 1e26 处只会得到 0。</li>
 * </ul>
 *
 * 本文件只放声明；程序在 {@code MPSTest}。编译：javac 两个文件一起（独立于
 * 应用类路径）；运行：java org.polaris2023.mps.MPSTest /path/to/lib。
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

    // ── 参考系图 / 帧作用域（ADR-0049 / ADR-0050）──────────────────────
    /** 新建根帧，返回帧 id（>= 1；0 = 失败）。 */
    public static native int cosmosFrameAddRoot(long world);
    /** 在 parent 下建子帧，原点相对父帧偏移 (dx,dy,dz) 米。 */
    public static native int cosmosFrameAddChild(long world, int parent,
            double dx, double dy, double dz);
    /** 在 parent 下建**转动**帧（行星固连系）：角速度 (wx,wy,wz) rad/s。 */
    public static native int cosmosFrameAddChildSpinning(long world, int parent,
            double dx, double dy, double dz, double wx, double wy, double wz);
    /** 设置帧角速度（0 = 停转）。返回 0 = 成功。 */
    public static native int cosmosFrameSetAngularVelocity(long world, int frame,
            double wx, double wy, double wz);
    /** 读帧角速度（3×f64）。返回 1 = 写出，0 = 帧不存在。 */
    public static native int cosmosFrameAngularVelocityOut(long world, int frame, long outXyz);
    /** 把刚体登记到 frame 下，帧内坐标由调用方给（多尺度场景的正确入口）。 */
    public static native int cosmosBodyAssignFrameLocal(long world, long body, int frame,
            double lx, double ly, double lz);
    /** 取消帧作用域。返回 1 = 取消了，0 = 本来就没有。 */
    public static native int cosmosBodyDetachFrame(long world, long body);
    /** 取帧内位置（3×f64）。返回 1 = 帧内坐标，0 = 根帧坐标。 */
    public static native int cosmosBodyFrameLocalOut(long world, long body, long outXyz);
    /** 刚体所属帧 id（1 起）；不带帧返回 0。 */
    public static native int cosmosBodyFrameId(long world, long body);
    /** 带帧刚体数。 */
    public static native int cosmosWorldFramedBodyCount(long world);
    /** 帧数（含根帧）。 */
    public static native int cosmosWorldFrameCount(long world);
    /** 两体位移（在最近公共祖先里算）。返回 0 = 成功，其余为 COSMOS_FRAME_* 码。 */
    public static native int cosmosSeparationBetweenBodies(long world, long a, long b, long outXyz);

    // ── 帧状态导出 / 回放（ADR-0052 / ADR-0053）────────────────────────
    /** 一个 scope 条目占几槽（12）。 */
    public static native int cosmosFrameScopeSlots();
    /** 一个 attach 条目占几槽（8）。 */
    public static native int cosmosFrameAttachSlots();
    /** 导出帧状态成 v3 两段槽；out 传 0 查容量（高 16 位 scope、低 16 位 attach）。 */
    public static native int cosmosWorldExportFrameSlots(long world,
            long outScopes, int outScopeItems, long outAttaches, int outAttachItems);
    /** 从两段槽恢复帧作用域（读档继续跑）。返回 0 = 成功。 */
    public static native int cosmosWorldRestoreFrameSlots(long world,
            long scopes, int scopeItems, long attaches, int attachItems);

    // ── 标准层级（ADR-0054）──────────────────────────────────────────
    /** 按层级建子帧（宇宙 0 → 星系 1 → 星域 2 → 标定点 3 → 恒星 4 → 行星 5 → 卫星 6）。 */
    public static native int cosmosFrameAddChildLeveled(long world, int parent,
            double dx, double dy, double dz, int level);
    /** 多恒星标定点：原点 = 质量加权质心。members = [x,y,z,mass, ...]。 */
    public static native int cosmosFrameSetBarycenter(long world, int frame,
            long members, int memberCount);
    /** 读帧声明的层级序号；未声明 -1、帧不存在 -2。 */
    public static native int cosmosFrameLevel(long world, int frame);
    /**
     * 设置帧名（星系名/星域名…）。
ull = 清除。
     * 名字不参与任何计算，只服务诊断与域存档（ADR-0056 §7）。
     */
    public static native int cosmosFrameSetName(long world, int frame, String name);
    /** 读帧名；没有名字或帧不存在 → 
ull。 */
    public static native String cosmosFrameName(long world, int frame);
    /** 彗星捕获 / 逃逸：把带帧体跨帧重挂。返回 0 = 成功。 */
    public static native int cosmosBodyReparentFrame(long world, long body, int newFrame);

    // ── 星域 i128 均匀格点（ADR-0055）────────────────────────────────
    // 索引是 i128，ABI/JNI 一律 **48 字节**（3 分量 × 16 字节大端补码）：
    // Java 侧 `new BigInteger(byte[16])` 直接读，不需要自定义解码。
    /** 按 i128 索引建星域帧；原点 = index × 2^edge_exp（由格点算）。 */
    public static native int cosmosFrameAddSector(long world, int galaxy, int edgeExp,
            byte[] indexBytes);
    /** 读星域索引（写 48 字节）+ 边长指数。返回 1 = 是星域帧。 */
    public static native int cosmosFrameSectorOut(long world, int frame,
            byte[] outIndexBytes, long outEdgeExp);
    /** 星系坐标 → 星域索引（写 48 字节）。返回 1 = 查到。 */
    public static native int cosmosWorldSectorOf(long world, double x, double y, double z,
            byte[] outIndexBytes);
    /** 星域索引的精确半径 2^52（写 16 字节大端补码）。 */
    public static native int cosmosSectorMaxIndexOut(byte[] outBytes);
    /** 每个分量的字节数（16）与完整索引的字节数（48）。 */
    public static native int cosmosSectorComponentBytes();
    public static native int cosmosSectorIndexBytes();

    // ── 宇宙域：BigInt 格点 + 生命周期（ADR-0056）────────────────────
    /** 在 universe 下建宇宙域帧；indexBytes 是 96 字节（3 × 32 字节大端补码）。 */
    public static native int cosmosFrameAddDomain(long world, int universe, int edgeExp,
            byte[] indexBytes);
    /** 读宇宙域索引（写 96 字节）+ 边长指数。返回 1 = 是域帧。 */
    public static native int cosmosFrameDomainOut(long world, int frame,
            byte[] outIndexBytes, long outEdgeExp);
    /** 世界坐标 → 宇宙域索引（写 96 字节）。返回 1 = 查到。 */
    public static native int cosmosWorldDomainOf(long world, double x, double y, double z,
            byte[] outIndexBytes);
    /** 每个分量 32 字节 / 完整索引 96 字节 / 默认边长指数。 */
    public static native int cosmosDomainComponentBytes();
    public static native int cosmosDomainIndexBytes();
    public static native int cosmosDomainDefaultEdgeExp();
    /** 生命周期：登记 / 卸载（冻结+存档）/ 加载（恢复）/ 查询。 */
    public static native int cosmosDomainRegister(long world, int frame);
    public static native int cosmosDomainUnload(long world, int frame);
    public static native int cosmosDomainLoad(long world, int frame);
    public static native int cosmosDomainIsLoaded(long world, int frame);
    public static native int cosmosDomainLoadedCount(long world);
    public static native int cosmosDomainUnloadedCount(long world);
    /** 卸载 + 归档到 dir 目录（ADR-0056 §7）。 */
    public static native int cosmosDomainArchive(long world, int frame, byte[] dir);
    /** 从 dir 目录的归档读回并恢复。 */
    public static native int cosmosDomainRestore(long world, int frame, byte[] dir);
    /** 世界级快照：存盘（含体定义与引力源）。路径必须是绝对路径。 */
    public static native int cosmosWorldSave(long world, byte[] path);
    /** 读一个宇宙域条目占多少 f64 槽（v5 录制段）。 */
    public static native int cosmosFrameDomainSlots();
    /** 导出帧作用域的宇宙域段（v5）。out 传 0 → 只查询，返回条目数。 */
    public static native int cosmosWorldExportFrameDomains(long world, long outDomains,
            int outItems);
    /** 给已推入的 scope 补宇宙域元数据（v5）。index 是 96 字节大端补码。 */
    public static native int debugRecordingPushFrameDomain(long world, int frameId, int edgeExp,
            byte[] index);
    /** 一个宇宙域条目占多少 f64 槽（录制段，27）。 */
    public static native int debugRecordingDomainSlots();
    /** 从裸域段恢复帧的宇宙域归属（v5 快捷路径的补丁）。 */
    public static native int cosmosWorldRestoreFrameDomains(long world, long domains, int items);
    /** 世界级快照：冷启动重建整个世界。 */
    public static native int cosmosWorldLoad(long world, byte[] path);
    /** 宇宙时间戳（ADR-0057）：整个世界共同的仿真时间轴。 */
    public static native long cosmosWorldTime(long world);
    /** 把时间轴设到某个时刻（只改标签）。 */
    public static native int cosmosWorldSetTime(long world, long micros);
    /** 按名字查帧，返回帧号（>=1），0 = 没找到。 */
    public static native int cosmosFrameByName(long world, byte[] name);
    /** 天体引力源数量。 */
    public static native int cosmosWorldCelestialCount(long world);
    /** 预置天体目录（ADR-0059）：在银河系里建出邻近恒星的 Star 帧。galaxy=0 表示自建。 */
    public static native int cosmosWorldBuildNearbyStars(long world, long galaxy);
    /** 把恒星注册成引力源；n=0 表示全部，否则只注册最近的 n 颗。 */
    public static native int cosmosWorldRegisterStellarGravity(long world, int n);
    /** 建出系外行星的 Planet 帧（挂在各自母恒星下）。 */
    public static native int cosmosWorldBuildExoplanets(long world);
    /** 把系外行星注册成引力源（质量未知的跳过）。 */
    public static native int cosmosWorldRegisterExoplanetGravity(long world);
    /** 天体引力源在根帧里的位置写进 out（3 个 double）。返回 0 = 成功。 */
    public static native int cosmosWorldCelestialRootPosition(long world, int index, double[] out);
    /** 读档 + 补算到世界现在；outSteps/outGap 是可选输出缓冲（0 = 不写）。 */
    public static native int cosmosDomainRestoreCatchUp(long world, int frame, byte[] path,
            long outSteps, long outGap);

    // ── 录制 v4：区块元数据进录制（ADR-0055）─────────────────────────
    /** 给已推入的 scope 补区块元数据；scopeId 与 pushFrameScope 完全相同。 */
    public static native int debugRecordingPushFrameSector(long world, int scopeId, int edgeExp,
            double x, double y, double z);
}
