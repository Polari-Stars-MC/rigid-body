use dioxus::prelude::*;
use dioxus_i18n::t;

// The code stays in module-level constants, not in `rsx!` string literals: a
// literal inside `rsx!` is parsed as a format string, so a brace in C would
// start an interpolation. Interpolating the constant as an expression renders
// the text verbatim.

const SCENE_REQUEST_C: &str = r##"// ⟦一个静态盒子就是一个 ColliderRequest。无需构建器，也无需逐形状插入。|A static box is one ColliderRequest. No builder, no per-shape insert.⟧
#define COLS 20
#define ROWS 20
#define STATIC_COUNT (COLS * ROWS + 2)

static struct InteractionGroupsDesc pair(unsigned memberships, unsigned filter) {
    struct InteractionGroupsDesc g = { memberships, filter };
    return g;
}

static void cuboid_request(struct ColliderRequest *r, double x, double y, double z,
                           double hx, double hy, double hz, double tilt_x) {
    r->shape.shape_type = 1;                  // ⟦ShapeType：1 = Cuboid|ShapeType: 1 = Cuboid⟧
    r->shape.a = hx;                          // ⟦半尺寸，三者都必须 > 0|half extents, all three must be > 0⟧
    r->shape.b = hy;
    r->shape.c = hz;
    r->translation = (struct Vec3){ x, y, z };
    r->rotation = (struct Quat){ sin(0.5 * tilt_x), 0.0, 0.0, cos(0.5 * tilt_x) };
    r->friction = 0.9;                        // ⟦每个部件都相同：同一个合并键|identical on every part: one merge key⟧
    r->density = 1.0;                         // ⟦被忽略：无父体的形状是静态的|ignored: parentless shapes are static⟧
    r->collision_groups = pair(0x1u, 0x1u);   // ⟦切勿将它们留为零，见“陷阱”一节|never leave these at zero, see the pitfall⟧
    r->solver_groups = pair(0x1u, 0x1u);
    r->erosion_margin = 0.0;                  // ⟦0 表示：采用预设的边距|0 means: take the preset's margin⟧
}

static ColliderHandleRaw bake_static_scene(struct WorldHandle *world) {
    struct ColliderRequest req[STATIC_COUNT];
    for (int i = 0; i < STATIC_COUNT; ++i) req[i] = (struct ColliderRequest){ 0 };
    for (int c = 0; c < COLS; ++c)
        for (int r = 0; r < ROWS; ++r)
            cuboid_request(&req[c * ROWS + r], (c - COLS / 2) * 2.0, 0.0,
                           (r - ROWS / 2) * 2.0, 1.0, 0.5, 1.0, 0.0);
    cuboid_request(&req[COLS * ROWS],      8.0, 0.9, -8.0, 2.0, 0.1, 2.0,  0.35);
    cuboid_request(&req[COLS * ROWS + 1], -8.0, 0.9,  8.0, 2.0, 0.1, 2.0, -0.35);

    struct Box3DPreset preset = box3d_preset_sticky();
    ColliderHandleRaw handles[STATIC_COUNT];  // ⟦out_capacity 至少为 count|out_capacity must be at least count⟧
    uint32_t written = world_merge_static_shapes(world, req, STATIC_COUNT, preset,
                                                 handles, STATIC_COUNT);
    return written == 1 ? handles[0] : 0;     // ⟦402 个请求只生成一个句柄|one handle for 402 requests⟧
}"##;

const SCENE_GROUPS_C: &str = r##"// ⟦成员组：这个部件是什么。过滤组：它可以接触什么。ABI 用|Memberships: what this part is. Filter: what it may touch. The ABI builds the⟧
// ⟦与测试构建该配对，因此两个方向必须一致。|pair with the AND test, so both directions must agree.⟧
req[i].collision_groups     = (struct InteractionGroupsDesc){ 0x1u, 0x2u };  // ⟦景物|scenery⟧
req[i].solver_groups        = (struct InteractionGroupsDesc){ 0x1u, 0x2u };
ball_req.collision_groups   = (struct InteractionGroupsDesc){ 0x2u, 0x1u };  // ⟦道具|props⟧
ball_req.solver_groups      = (struct InteractionGroupsDesc){ 0x2u, 0x1u };

// ⟦active_events 是键字段：每个需要上报的请求都要设置它。|active_events is a key field: set it on every request that has to report.⟧
req[i].active_events = 0x2;            // ⟦0b0010 = ActiveEvents::CONTACT_FORCE_EVENTS|0b0010 = ActiveEvents::CONTACT_FORCE_EVENTS⟧

// ⟦批量没有阈值字段。插入后：每个返回的句柄调用一次。|The batch has no threshold field. After insertion: one call per returned handle.⟧
collider_set_contact_force_event_threshold(world, static_scene, 500.0);

// ⟦接触力事件在每步之后到达，以复合体到移动体的配对形式出现。|Contact-force events arrive after a step, as compound-to-mover pairs.⟧
struct ContactForceEventRecord ev = world_get_contact_force_event(world, 0);
double peak = ev.max_force_magnitude;  // ⟦collider1 / collider2 标识该配对|collider1 / collider2 name the pair⟧"##;

const SCENE_PRESET_C: &str = r##"struct Box3DPreset standard = box3d_preset_default();  // ⟦摩擦力 0.6，恢复系数 0.2|friction 0.6, restitution 0.2⟧
struct Box3DPreset sticky   = box3d_preset_sticky();   // ⟦摩擦力 0.9，恢复系数 0.0|friction 0.9, restitution 0.0⟧
struct Box3DPreset bouncy   = box3d_preset_bouncy();   // ⟦摩擦力 0.2，恢复系数 0.7|friction 0.2, restitution 0.7⟧

// ⟦清零的预设会关闭所有替换，这是唯一能让|A zeroed preset switches every replacement off, which is the only way a⟧
// ⟦请求表达真正的 0.0 摩擦力或 0.0 恢复系数的方式。|request can express a real 0.0 friction or 0.0 restitution.⟧
struct Box3DPreset raw = (struct Box3DPreset){ 0 };
struct ColliderRequest flat = { 0 };
flat.shape.shape_type = 1;                 // ⟦Cuboid|Cuboid⟧
flat.shape.a = 1.0;
flat.shape.b = 0.5;
flat.shape.c = 1.0;
flat.friction = 0.0;                       // ⟦原始：保持 0.0   / 标准：变为 0.6|raw: stays 0.0   / standard: becomes 0.6⟧
flat.restitution = 0.0;                    // ⟦原始：保持 0.0   / 标准：变为 0.2|raw: stays 0.0   / standard: becomes 0.2⟧
flat.erosion_margin = 0.0;                 // ⟦原始：保持 0.0   / 标准：变为 0.01|raw: stays 0.0   / standard: becomes 0.01⟧"##;

const SCENE_PITFALL_C: &str = r##"// ⟦零初始化的请求会让两个组掩码都保持为 0。没有东西会填充它们。|Zero-initialised requests leave both group masks at 0. Nothing fills them in.⟧
struct ColliderRequest r = { 0 };
r.shape.shape_type = 1;
r.shape.a = 1.0;
r.shape.b = 0.5;
r.shape.c = 1.0;
r.translation = (struct Vec3){ 0.0, 0.0, 0.0 };
r.rotation = (struct Quat){ 0.0, 0.0, 0.0, 1.0 };
// ⟦r.collision_groups == { 0, 0 } 且 r.solver_groups == { 0, 0 }|r.collision_groups == { 0, 0 } and r.solver_groups == { 0, 0 }⟧

// ⟦两个空掩码的与测试：(0 & 0) != 0 为假，所以任何配对都无法通过。|AND test of two empty masks: (0 & 0) != 0 is false, so no pair ever passes.⟧
// ⟦world_merge_static_shapes 仍返回 1 个句柄，last_error_code() 保持|world_merge_static_shapes still returns 1 handle and last_error_code() stays⟧
// ⟦ERR_OK，因此烘焙报告成功，而该部件处于惰性状态。|ERR_OK, so the bake reports success and the part is inert.⟧

// ⟦完整的修复：在烘焙前为每个请求设置真实的掩码。|The whole fix: give every request real masks before the bake.⟧
r.collision_groups = (struct InteractionGroupsDesc){ 0x1u, 0x1u };
r.solver_groups = (struct InteractionGroupsDesc){ 0x1u, 0x1u };"##;

const SCENE_FULL_C: &str = r##"// ⟦scene.c——将 402 个静态部件烘焙为一个复合体，查询它，让一个球滚过它。|scene.c - bake 402 static parts into one compound, query it, run a ball over it.⟧
// ⟦构建：cc scene.c -I crates/mps-core/include -L target/release -lmps -lm|build: cc scene.c -I crates/mps-core/include -L target/release -lmps -lm⟧
#include <math.h>
#include <stdio.h>
#include "rigid_body.h"

#define COLS 20
#define ROWS 20
#define STATIC_COUNT (COLS * ROWS + 2)

static struct InteractionGroupsDesc pair(unsigned memberships, unsigned filter) {
    struct InteractionGroupsDesc g = { memberships, filter };
    return g;
}

static void cuboid_request(struct ColliderRequest *r, double x, double y, double z,
                           double hx, double hy, double hz, double tilt_x) {
    r->shape.shape_type = 1;                  // ⟦1 = Cuboid|1 = Cuboid⟧
    r->shape.a = hx;
    r->shape.b = hy;
    r->shape.c = hz;
    r->translation = (struct Vec3){ x, y, z };
    r->rotation = (struct Quat){ sin(0.5 * tilt_x), 0.0, 0.0, cos(0.5 * tilt_x) };
    r->friction = 0.9;                        // ⟦同一种材质：同一个合并组|one material: one merge group⟧
    r->density = 1.0;
    r->collision_groups = pair(0x1u, 0x1u);
    r->solver_groups = pair(0x1u, 0x1u);
    r->active_events = 0x2;                   // ⟦CONTACT_FORCE_EVENTS|CONTACT_FORCE_EVENTS⟧
    r->erosion_margin = 0.0;                  // ⟦采用预设边距|take the preset margin⟧
}

int main(void) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    if (world == NULL) return 1;

    struct ColliderRequest req[STATIC_COUNT];
    for (int i = 0; i < STATIC_COUNT; ++i) req[i] = (struct ColliderRequest){ 0 };
    for (int c = 0; c < COLS; ++c)
        for (int r = 0; r < ROWS; ++r)
            cuboid_request(&req[c * ROWS + r], (c - COLS / 2) * 2.0, 0.0,
                           (r - ROWS / 2) * 2.0, 1.0, 0.5, 1.0, 0.0);
    cuboid_request(&req[COLS * ROWS],      8.0, 0.9, -8.0, 2.0, 0.1, 2.0,  0.35);
    cuboid_request(&req[COLS * ROWS + 1], -8.0, 0.9,  8.0, 2.0, 0.1, 2.0, -0.35);

    struct Box3DPreset preset = box3d_preset_sticky();
    ColliderHandleRaw scene[STATIC_COUNT];    // ⟦out_capacity >= count，而不是 >= 1|out_capacity >= count, not >= 1⟧
    uint32_t written = world_merge_static_shapes(world, req, STATIC_COUNT, preset,
                                                 scene, STATIC_COUNT);
    if (written != 1 || last_error_code() != ERR_OK) return 2;

    // ⟦查询返回的是复合体本身，包含部件数量。|The query answers with the compound itself, part count included.⟧
    struct RayHit hit = query_cast_ray(world,
        (struct Vec3){ 0.0, 6.0, -18.0 }, (struct Vec3){ 0.0, -1.0, 0.0 },
        20.0, Bool_TRUE, (struct QueryFilterDesc){ 0 });
    if (hit.collider == 0) return 3;
    printf("ray hit the scene at y = %.3f, %llu parts\n",
           6.0 - hit.time_of_impact,
           (unsigned long long)collider_get_shape_count(world, hit.collider));

    // ⟦同一批次还附加移动体的碰撞体；带父体的请求永远不会|The same batch attaches the mover's collider; a parented request is never⟧
    // ⟦被合并，因此会作为自己的句柄返回。|merged, so it comes back as a handle of its own.⟧
    struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(BodyStatus_Dynamic);
    rigid_body_builder_set_translation(builder, (struct Vec3){ 0.0, 2.0, -18.0 });
    RigidBodyHandleRaw ball = world_insert_rigid_body(world, rigid_body_builder_build(builder));

    struct ColliderRequest ball_req = { 0 };
    ball_req.shape.shape_type = 0;             // ⟦0 = Ball|0 = Ball⟧
    ball_req.shape.a = 0.35;
    ball_req.translation = (struct Vec3){ 0.0, 0.0, 0.0 };
    ball_req.rotation = (struct Quat){ 0.0, 0.0, 0.0, 1.0 };
    ball_req.friction = 0.4;
    ball_req.restitution = 0.1;
    ball_req.density = 1.0;
    ball_req.collision_groups = pair(0x1u, 0x1u);
    ball_req.solver_groups = pair(0x1u, 0x1u);
    ball_req.body_parent = ball;
    ColliderHandleRaw ball_collider = 0;
    if (world_batch_add_colliders(world, &ball_req, 1, preset,
                                  &ball_collider, 1) != 1) return 4;

    // ⟦批量不带阈值，也不带运行时开关：两者都在这里设置。|The batch carries no threshold and no runtime switches: set both here.⟧
    collider_set_contact_force_event_threshold(world, scene[0], 500.0);
    world_apply_runtime_settings(world, 4, 1, 0, 1, 1, 1);

    for (int i = 0; i < 240; ++i) {
        world_step(world, 1.0 / 60.0);
        if (last_error_code() != ERR_OK) return 5;
    }

    struct Vec3 p;
    rigid_body_get_translation_out(world, ball, &p);
    printf("ball at (%.3f, %.3f, %.3f), %u contact-force events\n",
           p.x, p.y, p.z, world_contact_force_event_count(world));

    world_destroy(world);
    return 0;
}"##;

const SCENE_FULL_FFM: &str = r##"// ⟦通过 java.lang.foreign 运行 scene.c。批量入口正是本页|scene.c through java.lang.foreign. The batch entry is the reason this page has⟧
// ⟦需要 FFM 宿主的原因：mps-jni 没有发布 world_merge_static_shapes。|an FFM host at all: mps-jni publishes no world_merge_static_shapes.⟧
import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

public final class SceneFfm {
    static final int COLS = 20, ROWS = 20, STATIC_COUNT = COLS * ROWS + 2;

    static final MemoryLayout BOOL   = MemoryLayout.structLayout(JAVA_BYTE);
    static final MemoryLayout VEC3   = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
    static final MemoryLayout QUAT   = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE);
    static final MemoryLayout GROUPS = MemoryLayout.structLayout(JAVA_INT, JAVA_INT);
    // ⟦ShapeDesc 是 u32 加四个 f64；structLayout 会累加大小，因此填充是显式的。|ShapeDesc is u32 + four f64; structLayout sums sizes, so the pad is explicit.⟧
    static final MemoryLayout SHAPE  = MemoryLayout.structLayout(JAVA_INT, MemoryLayout.paddingLayout(4),
            C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE);
    // ⟦Box3DPreset：六个 f64，然后两个 u32，共 56 字节。|Box3DPreset: six f64 then two u32, 56 bytes.⟧
    static final MemoryLayout PRESET = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE,
            C_DOUBLE, C_DOUBLE, C_DOUBLE, JAVA_INT, JAVA_INT);
    // ⟦ColliderRequest，168 字节，按字段顺序。|ColliderRequest, 168 bytes, in field order.⟧
    static final MemoryLayout REQUEST = MemoryLayout.structLayout(SHAPE, VEC3, QUAT,
            C_DOUBLE,                 // ⟦friction           96|friction           96⟧
            C_DOUBLE,                 // ⟦restitution        104|restitution        104⟧
            C_DOUBLE,                 // ⟦density            112|density            112⟧
            GROUPS, GROUPS,           // ⟦collision / solver 120, 128|collision / solver 120, 128⟧
            JAVA_LONG,                // ⟦body_parent        136|body_parent        136⟧
            BOOL, MemoryLayout.paddingLayout(3),
            JAVA_INT,                 // ⟦active_events      148|active_events      148⟧
            JAVA_INT,                 // ⟦active_hooks       152|active_hooks       152⟧
            MemoryLayout.paddingLayout(4),
            C_DOUBLE);                // ⟦erosion_margin     160|erosion_margin     160⟧
    // ⟦RayHit：u64、f64、Vec3、u32；带尾部填充共 48 字节。|RayHit: u64, f64, Vec3, u32; 48 bytes with the tail pad.⟧
    static final MemoryLayout RAYHIT = MemoryLayout.structLayout(JAVA_LONG, C_DOUBLE, VEC3, JAVA_INT);
    // ⟦QueryFilterDesc，此处全为零：48 字节。|QueryFilterDesc, all zero here: 48 bytes.⟧
    static final MemoryLayout FILTER = MemoryLayout.structLayout(JAVA_INT, GROUPS, BOOL,
            MemoryLayout.paddingLayout(3), JAVA_LONG, BOOL, MemoryLayout.paddingLayout(7),
            JAVA_LONG, BOOL);

    public static void main(String[] args) throws Throwable {
        Linker linker = Linker.nativeLinker();
        try (Arena arena = Arena.ofConfined()) {
            // ⟦结构体返回值会让句柄先接收一个 SegmentAllocator；|A struct return makes the handle take a SegmentAllocator first;⟧
            // ⟦invokeExact 匹配静态类型，因此要按该类型绑定。|invokeExact matches the static type, so bind it as that type.⟧
            SegmentAllocator alloc = arena;
            SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(args[0]), arena);  // ⟦mps_ffm|mps_ffm⟧
            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(args[1]), arena);    // ⟦libmps|libmps⟧

            // ⟦struct Bool 的返回值是分组：句柄首先接收 Arena。|struct Bool returns are groups: the handle takes the arena first.⟧
            MethodHandle abiVersion = linker.downcallHandle(
                    probe.find("abi_version").orElseThrow(), FunctionDescriptor.of(JAVA_INT));
            MethodHandle supportsFfm = linker.downcallHandle(
                    probe.find("abi_supports_ffm").orElseThrow(), FunctionDescriptor.of(BOOL));
            int version = (int) abiVersion.invokeExact();
            boolean ffm = ((MemorySegment) supportsFfm.invokeExact(alloc)).get(JAVA_BYTE, 0L) != 0;
            if (version != 5 || !ffm) throw new IllegalStateException("probe: " + version);

            MethodHandle worldCreate = linker.downcallHandle(lib.find("world_create").orElseThrow(),
                    FunctionDescriptor.of(ADDRESS, VEC3));
            MethodHandle presetSticky = linker.downcallHandle(
                    lib.find("box3d_preset_sticky").orElseThrow(),
                    FunctionDescriptor.of(PRESET));                       // ⟦结构体按值返回|struct by value out⟧
            MethodHandle mergeStatic = linker.downcallHandle(
                    lib.find("world_merge_static_shapes").orElseThrow(),
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, ADDRESS, JAVA_INT,
                            PRESET, ADDRESS, JAVA_INT));
            MethodHandle castRay = linker.downcallHandle(lib.find("query_cast_ray").orElseThrow(),
                    FunctionDescriptor.of(RAYHIT, ADDRESS, VEC3, VEC3, C_DOUBLE, BOOL, FILTER));
            MethodHandle shapeCount = linker.downcallHandle(
                    lib.find("collider_get_shape_count").orElseThrow(),
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, JAVA_LONG));
            MethodHandle builderCreate = linker.downcallHandle(
                    lib.find("rigid_body_builder_create").orElseThrow(),
                    FunctionDescriptor.of(ADDRESS, JAVA_INT));
            MethodHandle setTranslation = linker.downcallHandle(
                    lib.find("rigid_body_builder_set_translation").orElseThrow(),
                    FunctionDescriptor.ofVoid(ADDRESS, VEC3));
            MethodHandle builderBuild = linker.downcallHandle(
                    lib.find("rigid_body_builder_build").orElseThrow(),
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle insertBody = linker.downcallHandle(
                    lib.find("world_insert_rigid_body").orElseThrow(),
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle addColliders = linker.downcallHandle(
                    lib.find("world_batch_add_colliders").orElseThrow(),
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, ADDRESS, JAVA_INT,
                            PRESET, ADDRESS, JAVA_INT));
            MethodHandle setThreshold = linker.downcallHandle(
                    lib.find("collider_set_contact_force_event_threshold").orElseThrow(),
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_LONG, C_DOUBLE));
            MethodHandle runtimeSettings = linker.downcallHandle(
                    lib.find("world_apply_runtime_settings").orElseThrow(),
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_INT, JAVA_INT,
                            JAVA_INT, JAVA_INT, JAVA_INT));
            MethodHandle worldStep = linker.downcallHandle(lib.find("world_step").orElseThrow(),
                    FunctionDescriptor.ofVoid(ADDRESS, C_DOUBLE));
            MethodHandle readOut = linker.downcallHandle(
                    lib.find("rigid_body_get_translation_out").orElseThrow(),
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_LONG, ADDRESS));
            MethodHandle eventCount = linker.downcallHandle(
                    lib.find("world_contact_force_event_count").orElseThrow(),
                    FunctionDescriptor.of(JAVA_INT, ADDRESS));
            MethodHandle lastCode = linker.downcallHandle(
                    lib.find("last_error_code").orElseThrow(), FunctionDescriptor.of(JAVA_INT));
            MethodHandle worldDestroy = linker.downcallHandle(
                    lib.find("world_destroy").orElseThrow(), FunctionDescriptor.ofVoid(ADDRESS));

            MemorySegment world = (MemorySegment) worldCreate.invokeExact(vec(arena, 0.0, -9.81, 0.0));
            if (world.address() == 0L) throw new IllegalStateException("world_create refused");

            // ⟦一个包含 402 个请求的连续数组；Arena 会将其清零，这|One contiguous array of 402 requests; the arena zero-fills it, which⟧
            // ⟦相当于 C 的 `{ 0 }` 初始化器。|is the C `{ 0 }` initialiser.⟧
            MemorySegment requests = arena.allocate(REQUEST.byteSize() * STATIC_COUNT, 8);
            for (int c = 0; c < COLS; c++)
                for (int r = 0; r < ROWS; r++)
                    cuboid(requests, c * ROWS + r, (c - COLS / 2) * 2.0, 0.0,
                            (r - ROWS / 2) * 2.0, 1.0, 0.5, 1.0, 0.0);
            cuboid(requests, COLS * ROWS,       8.0, 0.9, -8.0, 2.0, 0.1, 2.0,  0.35);
            cuboid(requests, COLS * ROWS + 1,  -8.0, 0.9,  8.0, 2.0, 0.1, 2.0, -0.35);

            MemorySegment preset = (MemorySegment) presetSticky.invokeExact(alloc);
            MemorySegment handles = arena.allocate(8L * STATIC_COUNT, 8);  // ⟦out_capacity >= count|out_capacity >= count⟧
            int written = (int) mergeStatic.invokeExact(world, requests, STATIC_COUNT,
                    preset, handles, STATIC_COUNT);
            if (written != 1 || (int) lastCode.invokeExact() != 0) {
                throw new IllegalStateException("merge: " + written);
            }
            long scene = handles.get(JAVA_LONG, 0L);

            // ⟦射线：原点、方向、最大 toi、solid、全零过滤器。|The ray: origin, direction, max toi, solid, all-zero filter.⟧
            MemorySegment hit = (MemorySegment) castRay.invokeExact(alloc, world,
                    vec(arena, 0.0, 6.0, -18.0), vec(arena, 0.0, -1.0, 0.0), 20.0,
                    bool(arena, true), arena.allocate(FILTER));
            long hitCollider = hit.get(JAVA_LONG, 0L);
            if (hitCollider == 0L) throw new IllegalStateException("ray missed");
            long parts = (long) shapeCount.invokeExact(world, hitCollider);
            System.out.printf("ray hit the scene at y = %.3f, %d parts%n",
                    6.0 - hit.get(C_DOUBLE, 8L), parts);

            // ⟦移动体：一个带父体的请求，因此批量永远不会合并它。|The mover: one parented request, so the batch never merges it.⟧
            MemorySegment builder = (MemorySegment) builderCreate.invokeExact(0);  // ⟦动态|Dynamic⟧
            setTranslation.invokeExact(builder, vec(arena, 0.0, 2.0, -18.0));
            long ball = (long) insertBody.invokeExact(world,
                    (MemorySegment) builderBuild.invokeExact(builder));
            if (ball == 0L) throw new IllegalStateException("ball refused");

            MemorySegment ballReq = arena.allocate(REQUEST);
            ballReq.set(JAVA_INT, 0L, 0);                  // ⟦ShapeType_Ball|ShapeType_Ball⟧
            ballReq.set(C_DOUBLE, 8L, 0.35);               // ⟦a = 半径|a = radius⟧
            ballReq.set(C_DOUBLE, 88L, 1.0);               // ⟦旋转 w|rotation w⟧
            ballReq.set(C_DOUBLE, 96L, 0.4);               // ⟦friction|friction⟧
            ballReq.set(C_DOUBLE, 104L, 0.1);              // ⟦restitution|restitution⟧
            ballReq.set(C_DOUBLE, 112L, 1.0);              // ⟦density|density⟧
            ballReq.set(JAVA_INT, 120L, 1);                // ⟦碰撞成员组|collision memberships⟧
            ballReq.set(JAVA_INT, 124L, 1);                // ⟦碰撞过滤组|collision filter⟧
            ballReq.set(JAVA_INT, 128L, 1);                // ⟦求解器成员组|solver memberships⟧
            ballReq.set(JAVA_INT, 132L, 1);                // ⟦求解器过滤组|solver filter⟧
            ballReq.set(JAVA_LONG, 136L, ball);            // ⟦body_parent|body_parent⟧
            MemorySegment ballOut = arena.allocate(8, 8);
            if ((int) addColliders.invokeExact(world, ballReq, 1, preset, ballOut, 1) != 1) {
                throw new IllegalStateException("ball collider refused");
            }

            // ⟦批量不带阈值，也不带运行时开关：两者都在这里设置。|The batch carries no threshold and no runtime switches: set both here.⟧
            setThreshold.invokeExact(alloc, world, scene, 500.0);
            runtimeSettings.invokeExact(alloc, world, 4, 1, 0, 1, 1, 1);

            for (int i = 0; i < 240; i++) {
                worldStep.invokeExact(world, 1.0 / 60.0);
                if ((int) lastCode.invokeExact() != 0) throw new IllegalStateException("step " + i);
            }

            MemorySegment p = arena.allocate(VEC3, 8);
            readOut.invokeExact(world, ball, p);
            System.out.printf("ball at (%.3f, %.3f, %.3f), %d contact-force events%n",
                    p.get(C_DOUBLE, 0L), p.get(C_DOUBLE, 8L), p.get(C_DOUBLE, 16L),
                    (int) eventCount.invokeExact(world));

            worldDestroy.invokeExact(world);
        }
    }

    // ⟦一个静态长方体请求；偏移量是 REQUEST 的字段。|One static cuboid request; the offsets are the fields of REQUEST.⟧
    static void cuboid(MemorySegment req, int index, double x, double y, double z,
                       double hx, double hy, double hz, double tiltX) {
        long b = index * REQUEST.byteSize();
        req.set(JAVA_INT, b, 1);                                 // ⟦ShapeType_Cuboid|ShapeType_Cuboid⟧
        req.set(C_DOUBLE, b + 8L, hx);
        req.set(C_DOUBLE, b + 16L, hy);
        req.set(C_DOUBLE, b + 24L, hz);
        req.set(C_DOUBLE, b + 40L, x);
        req.set(C_DOUBLE, b + 48L, y);
        req.set(C_DOUBLE, b + 56L, z);
        req.set(C_DOUBLE, b + 64L, Math.sin(0.5 * tiltX));       // ⟦四元数 i|quat i⟧
        req.set(C_DOUBLE, b + 88L, Math.cos(0.5 * tiltX));       // ⟦四元数 w|quat w⟧
        req.set(C_DOUBLE, b + 96L, 0.9);                         // ⟦friction|friction⟧
        req.set(C_DOUBLE, b + 112L, 1.0);                        // ⟦density|density⟧
        req.set(JAVA_INT, b + 120L, 1);                          // ⟦碰撞成员组|collision memberships⟧
        req.set(JAVA_INT, b + 124L, 1);                          // ⟦碰撞过滤组|collision filter⟧
        req.set(JAVA_INT, b + 128L, 1);                          // ⟦求解器成员组|solver memberships⟧
        req.set(JAVA_INT, b + 132L, 1);                          // ⟦求解器过滤组|solver filter⟧
        req.set(JAVA_INT, b + 148L, 2);                          // ⟦CONTACT_FORCE_EVENTS|CONTACT_FORCE_EVENTS⟧
    }

    static MemorySegment vec(Arena arena, double x, double y, double z) {
        MemorySegment v = arena.allocate(VEC3);
        v.set(C_DOUBLE, 0L, x);
        v.set(C_DOUBLE, 8L, y);
        v.set(C_DOUBLE, 16L, z);
        return v;
    }

    static MemorySegment bool(Arena arena, boolean value) {
        MemorySegment b = arena.allocate(BOOL);
        b.set(JAVA_BYTE, 0L, (byte) (value ? 1 : 0));
        return b;
    }
}"##;

const SCENE_FULL_RUST: &str = r##"// ⟦来自 Rust 宿主的相同烘焙与运行。批量布局就是|The same bake and run from a Rust host. The batch layout is the one in the⟧
// ⟦头文件里的布局，因此每个字段都是 #[repr(C)]，清零的请求也是有效值。|header, so every field is #[repr(C)] and a zeroed request is a valid value.⟧
use core::ffi::c_char;

const COLS: usize = 20;
const ROWS: usize = 20;
const STATIC_COUNT: usize = COLS * ROWS + 2;

#[repr(C)]
#[derive(Clone, Copy)]
struct Bool {
    _0: u8,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct Vec3 {
    x: f64,
    y: f64,
    z: f64,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct Quat {
    i: f64,
    j: f64,
    k: f64,
    w: f64,
}

// ⟦ShapeDesc：u32 再四个 f64；#[repr(C)] 会插入同样的四字节填充。|ShapeDesc: u32 then four f64; #[repr(C)] inserts the same four bytes of pad.⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct ShapeDesc {
    shape_type: u32,
    a: f64,
    b: f64,
    c: f64,
    d: f64,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct InteractionGroupsDesc {
    memberships: u32,
    filter: u32,
}

// ⟦168 字节，按头文件字段顺序。|168 bytes, in header field order.⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct ColliderRequest {
    shape: ShapeDesc,
    translation: Vec3,
    rotation: Quat,
    friction: f64,
    restitution: f64,
    density: f64,
    collision_groups: InteractionGroupsDesc,
    solver_groups: InteractionGroupsDesc,
    body_parent: u64,
    is_sensor: Bool,
    active_events: u32,
    active_hooks: u32,
    erosion_margin: f64,
}

// ⟦六个 f64，然后两个 u32 计数器：56 字节。|Six f64, then the two u32 counters: 56 bytes.⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct Box3DPreset {
    default_friction: f64,
    default_restitution: f64,
    default_density: f64,
    default_erosion_margin: f64,
    linear_damping: f64,
    angular_damping: f64,
    ccd_substeps: u32,
    solver_iterations: u32,
}

// ⟦u64、f64、Vec3、u32：带尾部填充共 48 字节。|u64, f64, Vec3, u32: 48 bytes with the tail pad.⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct RayHit {
    collider: u64,
    time_of_impact: f64,
    normal: Vec3,
    feature: u32,
}

// ⟦本场景中全为零；字段按头文件顺序排列。|All zero in this scene; the fields are in header order.⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct QueryFilterDesc {
    flags: u32,
    groups: InteractionGroupsDesc,
    use_groups: Bool,
    exclude_collider: u64,
    use_exclude_collider: Bool,
    exclude_rigid_body: u64,
    use_exclude_rigid_body: Bool,
}

struct WorldHandle {
    _private: [u8; 0],
}
struct RigidBodyBuilderHandle {
    _private: [u8; 0],
}
struct RigidBodyMemHandle {
    _private: [u8; 0],
}

unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn world_step(world: *mut WorldHandle, delta_seconds: f64);
    fn last_error_code() -> u32;
    fn last_error_message() -> *const c_char;

    fn rigid_body_builder_create(status: u32) -> *mut RigidBodyBuilderHandle;
    fn rigid_body_builder_set_translation(
        builder: *mut RigidBodyBuilderHandle,
        translation: Vec3,
    );
    fn rigid_body_builder_build(builder: *mut RigidBodyBuilderHandle) -> *mut RigidBodyMemHandle;
    fn world_insert_rigid_body(world: *mut WorldHandle, built: *mut RigidBodyMemHandle) -> u64;

    fn box3d_preset_sticky() -> Box3DPreset;
    fn world_merge_static_shapes(
        world: *mut WorldHandle,
        requests: *const ColliderRequest,
        count: u32,
        preset: Box3DPreset,
        out_handles: *mut u64,
        out_capacity: u32,
    ) -> u32;
    fn world_batch_add_colliders(
        world: *mut WorldHandle,
        requests: *const ColliderRequest,
        count: u32,
        preset: Box3DPreset,
        out_handles: *mut u64,
        out_capacity: u32,
    ) -> u32;

    fn query_cast_ray(
        world: *const WorldHandle,
        origin: Vec3,
        direction: Vec3,
        max_toi: f64,
        solid: Bool,
        filter: QueryFilterDesc,
    ) -> RayHit;
    fn collider_get_shape_count(world: *const WorldHandle, handle: u64) -> usize;
    fn collider_set_contact_force_event_threshold(
        world: *mut WorldHandle,
        handle: u64,
        threshold: f64,
    ) -> Bool;
    fn world_apply_runtime_settings(
        world: *mut WorldHandle,
        solver_iterations: u32,
        ccd_substeps: u32,
        collision_events: u32,
        contact_force_events: u32,
        enable_ccd: u32,
        enable_sleeping: u32,
    ) -> Bool;
    fn world_contact_force_event_count(world: *const WorldHandle) -> u32;
    fn rigid_body_get_translation_out(
        world: *const WorldHandle,
        handle: u64,
        out_translation: *mut Vec3,
    );
}

fn groups(memberships: u32, filter: u32) -> InteractionGroupsDesc {
    InteractionGroupsDesc {
        memberships,
        filter,
    }
}

// ⟦一个静态长方体请求：1 = ShapeType_Cuboid，半尺寸存放在 a/b/c。|One static cuboid request: 1 = ShapeType_Cuboid, half extents in a/b/c.⟧
fn cuboid_request(
    r: &mut ColliderRequest,
    x: f64,
    y: f64,
    z: f64,
    hx: f64,
    hy: f64,
    hz: f64,
    tilt_x: f64,
) {
    r.shape.shape_type = 1;
    r.shape.a = hx;
    r.shape.b = hy;
    r.shape.c = hz;
    r.translation = Vec3 { x, y, z };
    r.rotation = Quat {
        i: (0.5 * tilt_x).sin(),
        j: 0.0,
        k: 0.0,
        w: (0.5 * tilt_x).cos(),
    };
    r.friction = 0.9; // ⟦同一种材质：同一个合并组|one material: one merge group⟧
    r.density = 1.0;
    r.collision_groups = groups(0x1, 0x1);
    r.solver_groups = groups(0x1, 0x1);
    r.active_events = 0x2; // ⟦CONTACT_FORCE_EVENTS|CONTACT_FORCE_EVENTS⟧
    r.erosion_margin = 0.0; // ⟦采用预设边距|take the preset margin⟧
}

fn main() {
    unsafe {
        let world = world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        });
        if world.is_null() {
            let why = core::ffi::CStr::from_ptr(last_error_message());
            eprintln!("world: {}", why.to_string_lossy());
            return;
        }

        // ⟦C 的 `{ 0 }` 初始化器：每个字段都为零，因此组掩码必须|The C `{ 0 }` initialiser: every field zero, so the group masks must be⟧
        // ⟦在烘焙前填好。|filled in before the bake.⟧
        let empty: ColliderRequest = core::mem::zeroed();
        let mut requests = vec![empty; STATIC_COUNT];
        for c in 0..COLS {
            for r in 0..ROWS {
                cuboid_request(
                    &mut requests[c * ROWS + r],
                    (c as f64 - COLS as f64 / 2.0) * 2.0,
                    0.0,
                    (r as f64 - ROWS as f64 / 2.0) * 2.0,
                    1.0,
                    0.5,
                    1.0,
                    0.0,
                );
            }
        }
        cuboid_request(
            &mut requests[COLS * ROWS],
            8.0,
            0.9,
            -8.0,
            2.0,
            0.1,
            2.0,
            0.35,
        );
        cuboid_request(
            &mut requests[COLS * ROWS + 1],
            -8.0,
            0.9,
            8.0,
            2.0,
            0.1,
            2.0,
            -0.35,
        );

        let preset = box3d_preset_sticky();
        let mut handles = [0u64; STATIC_COUNT]; // ⟦out_capacity >= count，而不是 >= 1|out_capacity >= count, not >= 1⟧
        let written = world_merge_static_shapes(
            world,
            requests.as_ptr(),
            STATIC_COUNT as u32,
            preset,
            handles.as_mut_ptr(),
            STATIC_COUNT as u32,
        );
        if written != 1 || last_error_code() != 0 {
            eprintln!("merge: {}", written);
            world_destroy(world);
            return;
        }
        let scene = handles[0];

        // ⟦查询返回的是复合体本身，包含部件数量。|The query answers with the compound itself, part count included.⟧
        let hit = query_cast_ray(
            world,
            Vec3 {
                x: 0.0,
                y: 6.0,
                z: -18.0,
            },
            Vec3 {
                x: 0.0,
                y: -1.0,
                z: 0.0,
            },
            20.0,
            Bool { _0: 1 },
            core::mem::zeroed(),
        );
        if hit.collider == 0 {
            eprintln!("ray missed");
            world_destroy(world);
            return;
        }
        let parts = collider_get_shape_count(world, hit.collider);
        println!(
            "ray hit the scene at y = {:.3}, {} parts",
            6.0 - hit.time_of_impact,
            parts
        );

        // ⟦移动体：一个带父体的请求，因此批量永远不会合并它。|The mover: one parented request, so the batch never merges it.⟧
        let builder = rigid_body_builder_create(0); // ⟦BodyStatus_Dynamic|BodyStatus_Dynamic⟧
        rigid_body_builder_set_translation(
            builder,
            Vec3 {
                x: 0.0,
                y: 2.0,
                z: -18.0,
            },
        );
        let ball = world_insert_rigid_body(world, rigid_body_builder_build(builder));

        let mut ball_req: ColliderRequest = core::mem::zeroed();
        ball_req.shape.shape_type = 0; // ⟦ShapeType_Ball|ShapeType_Ball⟧
        ball_req.shape.a = 0.35;
        ball_req.rotation = Quat {
            i: 0.0,
            j: 0.0,
            k: 0.0,
            w: 1.0,
        };
        ball_req.friction = 0.4;
        ball_req.restitution = 0.1;
        ball_req.density = 1.0;
        ball_req.collision_groups = groups(0x1, 0x1);
        ball_req.solver_groups = groups(0x1, 0x1);
        ball_req.body_parent = ball;
        let mut ball_collider = 0u64;
        if world_batch_add_colliders(world, &ball_req, 1, preset, &mut ball_collider, 1) != 1 {
            eprintln!("ball collider refused");
            world_destroy(world);
            return;
        }

        // ⟦批量不带阈值，也不带运行时开关：两者都在这里设置。|The batch carries no threshold and no runtime switches: set both here.⟧
        collider_set_contact_force_event_threshold(world, scene, 500.0);
        world_apply_runtime_settings(world, 4, 1, 0, 1, 1, 1);

        for _ in 0..240 {
            world_step(world, 1.0 / 60.0);
            if last_error_code() != 0 {
                eprintln!("step: {}", last_error_code());
                break;
            }
        }

        let mut p = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        rigid_body_get_translation_out(world, ball, &mut p);
        println!(
            "ball at ({:.3}, {:.3}, {:.3}), {} contact-force events",
            p.x,
            p.y,
            p.z,
            world_contact_force_event_count(world)
        );

        world_destroy(world);
    }
}
// ⟦构建：cargo build --release -p mps-jni|build: cargo build --release -p mps-jni⟧
//        ⟦rustc scene.rs --edition 2024 -L target/release -lmps|rustc scene.rs --edition 2024 -L target/release -lmps⟧"##;

/// Baking a static scene — batch requests, merge keys, presets, groups, limits.
///
/// The prose is in `i18n/locales/*.ftl` (`sc-*`); every C symbol below is
/// declared in `crates/mps-core/include/rigid_body.h`, and every numeric field
/// tag is the one the ABI's shape and transform converters decode.
pub fn SceneTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-scene", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("sc-tag") } }
                h1 { class: "page-title", { t!("sc-title") } }
                p { class: "page-desc", { t!("sc-desc") } }
            }
            div { class: "page-index", "T·11" }
        }

        p { class: "p-lead", { t!("sc-intro") } }

        // ── 1. One request array, one insert ─────────────────────────────
        div { class: "section-card",
            h2 { class: "section-heading", { t!("sc-s1-title") } }
            p { class: "p-lead", { t!("sc-s1-lead") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(SCENE_REQUEST_C) } } }
            }
            p { class: "p-muted", { t!("sc-s1-note") } }
        }

        // ── 2. The merge key ─────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sc-s2-title") } }
            p { class: "p-lead", { t!("sc-s2-lead") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("sc-col-field") } }
                        th { { t!("sc-col-effect") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("sc-row-mat") } }
                            td { { t!("sc-row-mat-why") } }
                        }
                        tr {
                            td { { t!("sc-row-groups") } }
                            td { { t!("sc-row-groups-why") } }
                        }
                        tr {
                            td { { t!("sc-row-events") } }
                            td { { t!("sc-row-events-why") } }
                        }
                        tr {
                            td { { t!("sc-row-sensor") } }
                            td { { t!("sc-row-sensor-why") } }
                        }
                        tr {
                            td { { t!("sc-row-parent") } }
                            td { { t!("sc-row-parent-why") } }
                        }
                    }
                }
            }
            p { class: "p-muted", { t!("sc-s2-pose") } }
            p { class: "p-muted", { t!("sc-s2-groups") } }
            p { class: "p-muted", { t!("sc-s2-solver") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(SCENE_GROUPS_C) } } }
            }
            p { class: "p-note", { t!("sc-s2-events") } }
        }

        // ── 3. Presets and erosion ───────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sc-s3-title") } }
            p { class: "p-lead", { t!("sc-s3-lead") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("sc-col-preset") } }
                        th { { t!("sc-col-friction") } }
                        th { { t!("sc-col-rest") } }
                        th { { t!("sc-col-erosion") } }
                    } }
                    tbody {
                        tr {
                            td { "box3d_preset_default()" }
                            td { "0.6" }
                            td { "0.2" }
                            td { "0.01" }
                        }
                        tr {
                            td { "box3d_preset_sticky()" }
                            td { "0.9" }
                            td { "0.0" }
                            td { "0.01" }
                        }
                        tr {
                            td { "box3d_preset_bouncy()" }
                            td { "0.2" }
                            td { "0.7" }
                            td { "0.005" }
                        }
                    }
                }
            }
            p { class: "p-muted", { t!("sc-s3-erosion") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(SCENE_PRESET_C) } } }
            }
            p { class: "p-note", { t!("sc-s3-zero") } }
            p { class: "p-note", { t!("sc-s3-fields") } }
        }

        // ── 4. Costs, limits, what survives ──────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sc-s4-title") } }
            p { class: "p-lead", { t!("sc-s4-lead") } }
            ul { class: "ul-plain",
                li { { t!("sc-limit-requests") } }
                li { { t!("sc-limit-compound") } }
                li { { t!("sc-limit-buffer") } }
                li { { t!("sc-limit-partial") } }
            }
            h3 { class: "step-title", { t!("sc-s4-keep-title") } }
            ul { class: "ul-plain",
                li { { t!("sc-keep-1") } }
                li { { t!("sc-keep-2") } }
                li { { t!("sc-keep-3") } }
                li { { t!("sc-keep-4") } }
            }
            h3 { class: "step-title", { t!("sc-s4-lose-title") } }
            ul { class: "ul-plain",
                li { { t!("sc-lose-1") } }
                li { { t!("sc-lose-2") } }
                li { { t!("sc-lose-3") } }
                li { { t!("sc-lose-4") } }
            }
        }

        // ── 5. The pitfall ───────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sc-s5-title") } }
            p { class: "p-lead", { t!("sc-s5-lead") } }
            p { class: "p-muted", { t!("sc-s5-solver") } }
            p { class: "p-muted", { t!("sc-s5-measured") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(SCENE_PITFALL_C) } } }
            }
            div { class: "callout-note",
                p { { t!("sc-s5-fix") } }
            }
        }

        // ── 6. The complete bake and run ─────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sc-s6-title") } }
            p { class: "p-lead", { t!("sc-s6-lead") } }
            p { class: "p-muted", { t!("sc-s6-out") } }
            // jni omitted: mps-jni exports neither world_merge_static_shapes nor
            // world_batch_add_colliders, the two entries this scene is built on.
            div { class: "code-lang-group",
                pre { "data-lang": "c", code { { crate::code_loc::loc(SCENE_FULL_C) } } }
                pre { "data-lang": "ffm", code { { crate::code_loc::loc(SCENE_FULL_FFM) } } }
                pre { "data-lang": "rust", code { { crate::code_loc::loc(SCENE_FULL_RUST) } } }
            }
        }

        }
    }
}
