use dioxus::prelude::*;
use dioxus_i18n::t;

// The code stays in module-level constants, not in `rsx!` string literals: a
// literal inside `rsx!` is parsed as a format string, so a brace in C or Java
// would start an interpolation. Interpolating the constant as an expression
// renders the text verbatim.

const FLT_GROUPS_C: &str = r##"// ⟦memberships 表示碰撞体是什么；filter 表示它接受什么。这一对|Memberships is what a collider is; filter is what it accepts. The pair⟧
// ⟦只在两个方向都满足时才通过，所以一侧收窄就足够。|passes only when both directions meet, so one narrow side is enough.⟧

static struct InteractionGroupsDesc groups(unsigned memberships, unsigned filter) {
    struct InteractionGroupsDesc g = { memberships, filter };
    return g;
}

// ⟦场景自己的位，而不是引擎枚举。|The scene's own bits, not an engine enum.⟧
#define TEAM_A  0x1u   // ⟦玩家及其子弹|the player and its bullets⟧
#define TEAM_B  0x2u   // ⟦队友|teammates⟧
#define WORLD   0x4u   // ⟦关卡几何与道具|level geometry and props⟧
#define GATE    0x8u   // ⟦触发体积|trigger volumes⟧

// ⟦子弹：TEAM_A，只接受世界。|Bullet: TEAM_A, admitting only the world.⟧
collider_builder_set_collision_groups(bullet_hull, groups(TEAM_A, WORLD));

// ⟦队友：TEAM_B，接受世界和玩家。子弹已经|Teammate: TEAM_B, admitting the world and the player. The bullet already⟧
// ⟦拒绝 TEAM_B，所以子弹与队友这一对在子弹一侧就失败。|refuses TEAM_B, so the bullet-to-teammate pair fails on the bullet side.⟧
collider_builder_set_collision_groups(mate_hull, groups(TEAM_B, WORLD | TEAM_A));

// ⟦下面没有任何代码读回这些掩码；把预期的配对保持在宿主机中。|Nothing below reads these masks back; keep the intended pair in the host.⟧"##;

const FLT_SOLVER_C: &str = r##"// ⟦碰撞组决定这一对是否存在。求解器组决定|Collision groups decide whether the pair exists. Solver groups decide⟧
// ⟦已存在的一对是否允许推动。|whether an existing pair is allowed to push.⟧
struct ColliderBuilderHandle *hull = collider_builder_create_sphere(
    (struct Sphere){ { 0.0, 0.0, 0.0 }, 0.5 });

collider_builder_set_collision_groups(hull, groups(TEAM_A, WORLD | TEAM_B));
collider_builder_set_solver_groups(hull, groups(TEAM_A, WORLD));

// ⟦被求解器过滤的一对仍然是接触对：它仍然会被创建，仍然|A solver-filtered pair is still a contact pair: it is still created, still⟧
// ⟦报告接触事件，只是失去刚性冲量。|reports contact events, and only loses the rigid impulses.⟧

// ⟦插入后的同样两次写入，作用于插入返回的句柄。|The same two writes after insertion, on the handle the insert returned.⟧
ColliderHandleRaw hull_handle = world_insert_collider(world, collider_builder_build(hull));
collider_set_collision_groups(world, hull_handle, groups(TEAM_A, WORLD | TEAM_B));
collider_set_solver_groups(world, hull_handle, groups(TEAM_A, WORLD));"##;

const FLT_SENSOR_C: &str = r##"// ⟦一个标志，三个入口。|One flag, three entry points.⟧
collider_builder_set_sensor(gate_builder, Bool_TRUE);   // ⟦插入前|before insertion⟧
collider_set_sensor(world, gate_handle, Bool_TRUE);     // ⟦插入后|after insertion⟧

// ⟦批量通道把同一个标志作为请求字段携带。|The batch channel carries the same flag as a request field.⟧
struct ColliderRequest req = { 0 };
req.is_sensor = Bool_TRUE;

// ⟦没有读取该标志的 getter。|No getter reads the flag back.⟧"##;

const FLT_PROBE_C: &str = r##"struct Sphere probe = { { 3.0, 1.0, 0.0 }, 2.0 };   // ⟦以传感器为中心|centred on the sensor⟧
ColliderHandleRaw hits[8];

// ⟦flags 为 0 不做任何过滤：传感器会和实体一起返回。|flags 0 filters nothing: the sensor comes back with the solids.⟧
struct QueryFilterDesc plain = { 0 };
uint32_t all = query_intersect_sphere(world, probe, plain, hits, 8);

// ⟦flags 字是引擎自己的查询过滤掩码，原样转发。|The flags word is the engine's own query-filter mask, forwarded as is.⟧
plain.flags = 8u;                                  // ⟦1 << 3：丢弃传感器|1 << 3: drop sensors⟧
uint32_t solids = query_intersect_sphere(world, probe, plain, hits, 8);

// ⟦1 << 4 做相反的事，只保留传感器。|1 << 4 does the opposite and keeps only sensors.⟧
plain.flags = 16u;
uint32_t gates_only = query_intersect_sphere(world, probe, plain, hits, 8);"##;

const FLT_PAIR_C: &str = r##"// ⟦精确的一条配对，不管掩码怎么说。两个碰撞体都不改动一位。|One exact pair, whatever the masks say. Neither collider changes a bit.⟧
world_set_collision_enabled(world, prop_a_collider, prop_b_collider, Bool_FALSE);

// ⟦两个碰撞体可以属于不同的刚体，也可以不属于任何刚体。这个|The two colliders may belong to different bodies or to none at all. The⟧
// ⟦开关会跨 world_step 保持，并在下一步清除这一对的接触流形。|switch survives world_step and clears the pair's manifolds on the next one.⟧

// ⟦它返回 void：没有读取当前设置的 getter，而且 mps-jni|It returns void: there is no getter for the current setting, and mps-jni⟧
// ⟦也没有为这个调用导出绑定。|exports no binding for the call.⟧"##;

const FLT_QUERY_C: &str = r##"// ⟦按调用生效，而不是按配对：查询过滤器可以排除一个碰撞体和一个|Per call, not per pair: a query filter can subtract one collider and one⟧
// ⟦刚体，各自有独立的开关。|rigid body, each behind its own switch.⟧
struct QueryFilterDesc probe_filter = { 0 };
probe_filter.exclude_collider = gate;              // ⟦一个碰撞体句柄|one collider handle⟧
probe_filter.use_exclude_collider = Bool_TRUE;     // ⟦0 表示保留|0 leaves it in⟧
probe_filter.exclude_rigid_body = player;          // ⟦一个刚体句柄|one rigid body handle⟧
probe_filter.use_exclude_rigid_body = Bool_TRUE;

uint32_t kept = query_intersect_sphere(world, probe, probe_filter, hits, 8);

// ⟦组配对在这里是可选的：只在设置了 use_groups 时才测试。|A group pair is optional here: it is tested only when use_groups is set.⟧
probe_filter.use_groups = Bool_TRUE;
probe_filter.groups = groups(TEAM_A, WORLD);

// ⟦已禁用的配对不在此结构中。在世界中关掉的一对|The disabled pair is not in this structure. A pair switched off in the⟧
// ⟦除非过滤器指定某一侧，否则仍会以每个碰撞体一个命中返回。|world still answers as one hit per collider unless the filter names a side.⟧"##;

const FLT_QUERY_JAVA: &str = r##"// ⟦形状之后有八个位置参数。顺序固定。|Eight positional arguments after the shape. The order is fixed.⟧
try (Arena arena = Arena.ofConfined()) {
    MemorySegment out = arena.allocate(8 * 8);   // ⟦8 个 ColliderHandleRaw 槽位，每个 u64|8 ColliderHandleRaw slots, u64 each⟧
    int hits = queryIntersectSphere(world, 3.0, 1.0, 0.0, 2.0,
            0,                  // ⟦flags：0 保留传感器，8 丢弃它们|flags: 0 keeps sensors, 8 drops them⟧
            0,                  // ⟦memberships|memberships⟧
            0,                  // ⟦filter|filter⟧
            0,                  // ⟦useGroups|useGroups⟧
            0,                  // ⟦excludeCollider|excludeCollider⟧
            0,                  // ⟦useExcludeCollider|useExcludeCollider⟧
            player,             // ⟦excludeRigidBody|excludeRigidBody⟧
            1,                  // ⟦useExcludeRigidBody|useExcludeRigidBody⟧
            out.address(), 8);
}"##;

const FLT_SCENE_C: &str = r##"// ⟦filters.c —— 一个场景，四种过滤行为。|filters.c - one scene, four filtering behaviours.⟧
// ⟦构建：cc filters.c -I crates/mps-core/include -L target/release -lmps|build: cc filters.c -I crates/mps-core/include -L target/release -lmps⟧
#include <stdio.h>
#include "rigid_body.h"

#define TEAM_A 0x1u   // ⟦玩家及其子弹|the player and its bullets⟧
#define TEAM_B 0x2u   // ⟦队友|teammates⟧
#define WORLD  0x4u   // ⟦关卡几何与道具|level geometry and props⟧
#define GATE   0x8u   // ⟦触发体积|trigger volumes⟧

static struct InteractionGroupsDesc groups(unsigned memberships, unsigned filter) {
    struct InteractionGroupsDesc g = { memberships, filter };
    return g;
}

static RigidBodyHandleRaw falling_body(struct WorldHandle *world, double x, double y, double z,
                                       double vx, double vy, double vz) {
    struct RigidBodyBuilderHandle *b = rigid_body_builder_create(BodyStatus_Dynamic);
    rigid_body_builder_set_translation(b, (struct Vec3){ x, y, z });
    rigid_body_builder_set_linvel(b, (struct Vec3){ vx, vy, vz });
    return world_insert_rigid_body(world, rigid_body_builder_build(b));
}

static ColliderHandleRaw ball_on(struct WorldHandle *world, double radius,
                                 struct InteractionGroupsDesc mask,
                                 RigidBodyHandleRaw body) {
    struct ColliderBuilderHandle *b =
        collider_builder_create_sphere((struct Sphere){ { 0.0, 0.0, 0.0 }, radius });
    collider_builder_set_collision_groups(b, mask);
    return body == 0 ? world_insert_collider(world, collider_builder_build(b))
                     : world_insert_collider_with_parent(world, collider_builder_build(b), body);
}

int main(void) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    if (world == NULL) return 1;

    // ⟦世界：一个静态长方体，顶面为 y = 0.1。|The world: one static cuboid whose top face is y = 0.1.⟧
    struct ColliderBuilderHandle *floor_builder =
        collider_builder_create_ex((struct ShapeDesc){ ShapeType_Cuboid, 20.0, 0.1, 20.0, 0.0 });
    collider_builder_set_collision_groups(floor_builder, groups(WORLD, TEAM_A | TEAM_B | WORLD));
    world_insert_collider(world, collider_builder_build(floor_builder));

    // ⟦玩家：落到世界上。|Player: falls onto the world.⟧
    RigidBodyHandleRaw player = falling_body(world, 3.0, 1.0, 0.0, 0.0, 0.0, 0.0);
    ball_on(world, 0.5, groups(TEAM_A, WORLD | TEAM_B | GATE), player);

    // ⟦传感器：玩家生成在它内部。它的掩码接受玩家，所以|Sensor: the player spawns inside it. Its masks admit the player, so⟧
    // ⟦只有传感器标志让它不产生推力；它仍然报告重叠。|only the sensor flag keeps it from pushing; it still reports overlaps.⟧
    struct ColliderBuilderHandle *gate_builder =
        collider_builder_create_sphere((struct Sphere){ { 3.0, 1.0, 0.0 }, 1.5 });
    collider_builder_set_sensor(gate_builder, Bool_TRUE);
    collider_builder_set_collision_groups(gate_builder, groups(GATE, TEAM_A));
    ColliderHandleRaw gate = world_insert_collider(world, collider_builder_build(gate_builder));

    // ⟦队友：TEAM_B，站在子弹的路径上。|Teammate: TEAM_B, standing in the bullet's path.⟧
    RigidBodyHandleRaw mate = falling_body(world, 0.0, 1.0, 4.0, 0.0, 0.0, 0.0);
    ball_on(world, 0.5, groups(TEAM_B, WORLD | TEAM_A), mate);

    // ⟦子弹：TEAM_A，只接受世界。它和队友在两个方向上都|Bullet: TEAM_A, admitting only the world. It and the teammate share no⟧
    // ⟦没有共同接受的位，所以它会穿过队友。|admitted bit in either direction, so it passes through the teammate.⟧
    RigidBodyHandleRaw bullet = falling_body(world, 0.0, 1.0, 8.0, 0.0, 0.0, -20.0);
    ball_on(world, 0.05, groups(TEAM_A, WORLD), bullet);

    // ⟦两个掩码确实互相接受的道具。|Two props whose masks do admit each other.⟧
    RigidBodyHandleRaw prop_a = falling_body(world, -6.0, 5.0, 0.0, 0.0, 0.0, 0.0);
    ColliderHandleRaw prop_a_collider = ball_on(world, 0.5, groups(WORLD, WORLD), prop_a);

    struct ColliderBuilderHandle *prop_b_builder =
        collider_builder_create_sphere((struct Sphere){ { -6.0, 2.0, 0.0 }, 0.5 });
    collider_builder_set_collision_groups(prop_b_builder, groups(WORLD, WORLD));
    ColliderHandleRaw prop_b_collider =
        world_insert_collider(world, collider_builder_build(prop_b_builder));

    // ⟦显式排除：道具 A 穿过道具 B 落到世界上。|The explicit exclusion: prop A drops through prop B onto the world.⟧
    world_set_collision_enabled(world, prop_a_collider, prop_b_collider, Bool_FALSE);

    for (int i = 0; i < 120; ++i) world_step(world, 1.0 / 60.0);

    struct Vec3 p, mate_p, bullet_p, prop_p;
    rigid_body_get_translation_out(world, player, &p);
    rigid_body_get_translation_out(world, mate, &mate_p);
    rigid_body_get_translation_out(world, bullet, &bullet_p);
    rigid_body_get_translation_out(world, prop_a, &prop_p);
    printf("player y %.3f  teammate x %.3f  bullet z %.3f  prop y %.3f\n",
           p.y, mate_p.x, bullet_p.z, prop_p.y);

    // ⟦以传感器为中心的探测：三次命中，每次排除后剩两次。|A probe centred on the sensor: three hits, then two after each removal.⟧
    struct Sphere probe = { { 3.0, 1.0, 0.0 }, 2.0 };
    ColliderHandleRaw hits[8];

    struct QueryFilterDesc plain = { 0 };
    uint32_t all = query_intersect_sphere(world, probe, plain, hits, 8);

    plain.flags = 8u;                                   // ⟦丢弃传感器|drop sensors⟧
    uint32_t no_sensor = query_intersect_sphere(world, probe, plain, hits, 8);

    struct QueryFilterDesc no_player = { 0 };
    no_player.exclude_rigid_body = player;
    no_player.use_exclude_rigid_body = Bool_TRUE;
    uint32_t no_body = query_intersect_sphere(world, probe, no_player, hits, 8);

    struct QueryFilterDesc no_gate = { 0 };
    no_gate.exclude_collider = gate;
    no_gate.use_exclude_collider = Bool_TRUE;
    uint32_t no_collider = query_intersect_sphere(world, probe, no_gate, hits, 8);

    printf("probe: all %u, no sensors %u, no player body %u, no sensor collider %u\n",
           all, no_sensor, no_body, no_collider);

    // ⟦已禁用的配对仍然是两次命中：这里的排除按调用生效。|The disabled pair is still two hits: exclusion here is per call.⟧
    struct Sphere prop_probe = { { -6.0, 2.0, 0.0 }, 2.0 };
    uint32_t props_all =
        query_intersect_sphere(world, prop_probe, (struct QueryFilterDesc){ 0 }, hits, 8);

    struct QueryFilterDesc no_b = { 0 };
    no_b.exclude_collider = prop_b_collider;
    no_b.use_exclude_collider = Bool_TRUE;
    uint32_t props_one_less = query_intersect_sphere(world, prop_probe, no_b, hits, 8);

    printf("props: with the disabled pair %u, after excluding prop B %u\n",
           props_all, props_one_less);

    printf("last error %u\n", last_error_code());
    world_destroy(world);
    return 0;
}"##;

const FLT_SCENE_FFM: &str = r##"// ⟦通过 java.lang.foreign 运行 filters.c。显式的配对开关正是|filters.c through java.lang.foreign. The explicit pair switch is the reason⟧
// ⟦本页有 FFM 宿主的原因：mps-jni 没有导出 world_set_collision_enabled。|this page has an FFM host: mps-jni exports no world_set_collision_enabled.⟧
import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

public final class FiltersFfm {
    static final int TEAM_A = 0x1, TEAM_B = 0x2, WORLD = 0x4, GATE = 0x8;

    static final MemoryLayout BOOL   = MemoryLayout.structLayout(JAVA_BYTE);
    static final MemoryLayout VEC3   = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
    static final MemoryLayout GROUPS = MemoryLayout.structLayout(JAVA_INT, JAVA_INT);
    static final MemoryLayout SHAPE  = MemoryLayout.structLayout(JAVA_INT, MemoryLayout.paddingLayout(4),
            C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE);
    static final MemoryLayout SPHERE = MemoryLayout.structLayout(VEC3, C_DOUBLE);
    // ⟦QueryFilterDesc：flags、groups、use_groups、exclude_collider、|QueryFilterDesc: flags, groups, use_groups, exclude_collider,⟧
    // ⟦use_exclude_collider、exclude_rigid_body、use_exclude_rigid_body。|use_exclude_collider, exclude_rigid_body, use_exclude_rigid_body.⟧
    static final MemoryLayout FILTER = MemoryLayout.structLayout(JAVA_INT, GROUPS, BOOL,
            MemoryLayout.paddingLayout(3), JAVA_LONG, BOOL, MemoryLayout.paddingLayout(7),
            JAVA_LONG, BOOL);

    public static void main(String[] args) throws Throwable {
        Linker linker = Linker.nativeLinker();
        try (Arena arena = Arena.ofConfined()) {
            // ⟦结构体返回值会让句柄先接收一个 SegmentAllocator；|A struct return makes the handle take a SegmentAllocator first;⟧
            // ⟦invokeExact 匹配静态类型，所以按该类型绑定。|invokeExact matches the static type, so bind it as that type.⟧
            SegmentAllocator alloc = arena;
            SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(args[0]), arena);  // ⟦mps_ffm|mps_ffm⟧
            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(args[1]), arena);    // ⟦libmps|libmps⟧

            MethodHandle supportsFfm = linker.downcallHandle(
                    probe.find("abi_supports_ffm").orElseThrow(), FunctionDescriptor.of(BOOL));
            if (((MemorySegment) supportsFfm.invokeExact(alloc)).get(JAVA_BYTE, 0L) == 0) {
                throw new IllegalStateException("probe: no FFM surface");
            }

            Api api = new Api(linker, lib);
            MemorySegment world = (MemorySegment) api.worldCreate.invokeExact(vec(arena, 0.0, -9.81, 0.0));
            if (world.address() == 0L) throw new IllegalStateException("world_create refused");

            // ⟦世界：一个静态长方体，顶面为 y = 0.1。|The world: one static cuboid whose top face is y = 0.1.⟧
            MemorySegment floor = (MemorySegment) api.createEx.invokeExact(
                    shape(arena, 1 /* ⟦Cuboid|Cuboid⟧ */, 20.0, 0.1, 20.0));
            api.setGroups.invokeExact(floor, groups(arena, WORLD, TEAM_A | TEAM_B | WORLD));
            api.insertCollider.invokeExact(world, (MemorySegment) api.colliderBuild.invokeExact(floor));

            // ⟦玩家：落到世界上。|Player: falls onto the world.⟧
            long player = api.fallingBody(arena, world, 3.0, 1.0, 0.0, 0.0, 0.0, 0.0);
            api.ballOn(arena, world, 0.5, groups(arena, TEAM_A, WORLD | TEAM_B | GATE), player);

            // ⟦传感器：玩家生成在它内部。它的掩码接受玩家，所以|Sensor: the player spawns inside it. Its masks admit the player, so⟧
            // ⟦只有传感器标志让它不产生推力；它仍然报告重叠。|only the sensor flag keeps it from pushing; it still reports overlaps.⟧
            MemorySegment gateBuilder = (MemorySegment) api.createSphere.invokeExact(
                    sphere(arena, 3.0, 1.0, 0.0, 1.5));
            api.setSensor.invokeExact(gateBuilder, bool(arena, true));
            api.setGroups.invokeExact(gateBuilder, groups(arena, GATE, TEAM_A));
            long gate = (long) api.insertCollider.invokeExact(world,
                    (MemorySegment) api.colliderBuild.invokeExact(gateBuilder));

            // ⟦队友：TEAM_B，站在子弹的路径上。|Teammate: TEAM_B, standing in the bullet's path.⟧
            long mate = api.fallingBody(arena, world, 0.0, 1.0, 4.0, 0.0, 0.0, 0.0);
            api.ballOn(arena, world, 0.5, groups(arena, TEAM_B, WORLD | TEAM_A), mate);

            // ⟦子弹：TEAM_A，只接受世界。它和队友|Bullet: TEAM_A, admitting only the world. It and the teammate share⟧
            // ⟦在两个方向上都没有共同接受的位，所以它会穿过队友。|no admitted bit in either direction, so it passes through the mate.⟧
            long bullet = api.fallingBody(arena, world, 0.0, 1.0, 8.0, 0.0, 0.0, -20.0);
            api.ballOn(arena, world, 0.05, groups(arena, TEAM_A, WORLD), bullet);

            // ⟦两个掩码确实互相接受的道具。|Two props whose masks do admit each other.⟧
            long propA = api.fallingBody(arena, world, -6.0, 5.0, 0.0, 0.0, 0.0, 0.0);
            long propACollider = api.ballOn(arena, world, 0.5,
                    groups(arena, WORLD, WORLD), propA);
            MemorySegment propB = (MemorySegment) api.createSphere.invokeExact(
                    sphere(arena, -6.0, 2.0, 0.0, 0.5));
            api.setGroups.invokeExact(propB, groups(arena, WORLD, WORLD));
            long propBCollider = (long) api.insertCollider.invokeExact(world,
                    (MemorySegment) api.colliderBuild.invokeExact(propB));

            // ⟦显式排除：道具 A 穿过道具 B 落到世界上。|The explicit exclusion: prop A drops through prop B onto the world.⟧
            api.setPair.invokeExact(world, propACollider, propBCollider, bool(arena, false));

            for (int i = 0; i < 120; i++) api.step.invokeExact(world, 1.0 / 60.0);

            MemorySegment p = arena.allocate(VEC3, 8);
            MemorySegment mateP = arena.allocate(VEC3, 8);
            MemorySegment bulletP = arena.allocate(VEC3, 8);
            MemorySegment propP = arena.allocate(VEC3, 8);
            api.readOut.invokeExact(world, player, p);
            api.readOut.invokeExact(world, mate, mateP);
            api.readOut.invokeExact(world, bullet, bulletP);
            api.readOut.invokeExact(world, propA, propP);
            System.out.printf("player y %.3f  teammate x %.3f  bullet z %.3f  prop y %.3f%n",
                    p.get(C_DOUBLE, 8L), mateP.get(C_DOUBLE, 0L),
                    bulletP.get(C_DOUBLE, 16L), propP.get(C_DOUBLE, 8L));

            // ⟦以传感器为中心的探测：三次命中，每次排除后剩两次。|A probe centred on the sensor: three hits, then two after each removal.⟧
            MemorySegment probeSphere = sphere(arena, 3.0, 1.0, 0.0, 2.0);
            MemorySegment hits = arena.allocate(64, 8);    // ⟦8 个 ColliderHandleRaw 槽位|8 ColliderHandleRaw slots⟧

            MemorySegment plain = arena.allocate(FILTER);
            int all = (int) api.intersect.invokeExact(world, probeSphere, plain, hits, 8);

            plain.set(JAVA_INT, 0L, 8);                    // ⟦丢弃传感器|drop sensors⟧
            int noSensor = (int) api.intersect.invokeExact(world, probeSphere, plain, hits, 8);

            MemorySegment noPlayer = arena.allocate(FILTER);
            noPlayer.set(JAVA_LONG, 32L, player);          // ⟦exclude_rigid_body|exclude_rigid_body⟧
            noPlayer.set(JAVA_BYTE, 40L, (byte) 1);        // ⟦use_exclude_rigid_body|use_exclude_rigid_body⟧
            int noBody = (int) api.intersect.invokeExact(world, probeSphere, noPlayer, hits, 8);

            MemorySegment noGate = arena.allocate(FILTER);
            noGate.set(JAVA_LONG, 16L, gate);              // ⟦exclude_collider|exclude_collider⟧
            noGate.set(JAVA_BYTE, 24L, (byte) 1);          // ⟦use_exclude_collider|use_exclude_collider⟧
            int noCollider = (int) api.intersect.invokeExact(world, probeSphere, noGate, hits, 8);

            System.out.printf("probe: all %d, no sensors %d, no player body %d, no sensor collider %d%n",
                    all, noSensor, noBody, noCollider);

            // ⟦已禁用的配对仍然是两次命中：这里的排除按调用生效。|The disabled pair is still two hits: exclusion here is per call.⟧
            MemorySegment propProbe = sphere(arena, -6.0, 2.0, 0.0, 2.0);
            int propsAll = (int) api.intersect.invokeExact(world, propProbe,
                    arena.allocate(FILTER), hits, 8);

            MemorySegment noB = arena.allocate(FILTER);
            noB.set(JAVA_LONG, 16L, propBCollider);        // ⟦exclude_collider|exclude_collider⟧
            noB.set(JAVA_BYTE, 24L, (byte) 1);             // ⟦use_exclude_collider|use_exclude_collider⟧
            int propsOneLess = (int) api.intersect.invokeExact(world, propProbe, noB, hits, 8);

            System.out.printf("props: with the disabled pair %d, after excluding prop B %d%n",
                    propsAll, propsOneLess);

            System.out.printf("last error %d%n", (int) api.lastCode.invokeExact());
            api.destroy.invokeExact(world);
        }
    }

    // ⟦每个需要多于一次调用的句柄，集中放在一处。|The handles that need more than one call each, kept in one place.⟧
    static final class Api {
        final MethodHandle worldCreate, createEx, createSphere, setGroups, setSensor,
                colliderBuild, insertCollider, insertWithParent, builderCreate, setTranslation,
                setLinvel, builderBuild, insertBody, setPair, step, readOut, intersect,
                lastCode, destroy;

        Api(Linker linker, SymbolLookup lib) {
            worldCreate = down(linker, lib, "world_create",
                    FunctionDescriptor.of(ADDRESS, VEC3));
            createEx = down(linker, lib, "collider_builder_create_ex",
                    FunctionDescriptor.of(ADDRESS, SHAPE));
            createSphere = down(linker, lib, "collider_builder_create_sphere",
                    FunctionDescriptor.of(ADDRESS, SPHERE));
            setGroups = down(linker, lib, "collider_builder_set_collision_groups",
                    FunctionDescriptor.ofVoid(ADDRESS, GROUPS));
            setSensor = down(linker, lib, "collider_builder_set_sensor",
                    FunctionDescriptor.ofVoid(ADDRESS, BOOL));
            colliderBuild = down(linker, lib, "collider_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            insertCollider = down(linker, lib, "world_insert_collider",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            insertWithParent = down(linker, lib, "world_insert_collider_with_parent",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS, JAVA_LONG));
            builderCreate = down(linker, lib, "rigid_body_builder_create",
                    FunctionDescriptor.of(ADDRESS, JAVA_INT));
            setTranslation = down(linker, lib, "rigid_body_builder_set_translation",
                    FunctionDescriptor.ofVoid(ADDRESS, VEC3));
            setLinvel = down(linker, lib, "rigid_body_builder_set_linvel",
                    FunctionDescriptor.ofVoid(ADDRESS, VEC3));
            builderBuild = down(linker, lib, "rigid_body_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            insertBody = down(linker, lib, "world_insert_rigid_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            setPair = down(linker, lib, "world_set_collision_enabled",
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_LONG, JAVA_LONG, BOOL));
            step = down(linker, lib, "world_step",
                    FunctionDescriptor.ofVoid(ADDRESS, C_DOUBLE));
            readOut = down(linker, lib, "rigid_body_get_translation_out",
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_LONG, ADDRESS));
            intersect = down(linker, lib, "query_intersect_sphere",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, SPHERE, FILTER, ADDRESS, JAVA_INT));
            lastCode = down(linker, lib, "last_error_code", FunctionDescriptor.of(JAVA_INT));
            destroy = down(linker, lib, "world_destroy", FunctionDescriptor.ofVoid(ADDRESS));
        }

        long fallingBody(Arena arena, MemorySegment world, double x, double y, double z,
                         double vx, double vy, double vz) throws Throwable {
            MemorySegment b = (MemorySegment) builderCreate.invokeExact(0);  // ⟦Dynamic|Dynamic⟧
            setTranslation.invokeExact(b, vec(arena, x, y, z));
            setLinvel.invokeExact(b, vec(arena, vx, vy, vz));
            return (long) insertBody.invokeExact(world,
                    (MemorySegment) builderBuild.invokeExact(b));
        }

        long ballOn(Arena arena, MemorySegment world, double radius,
                    MemorySegment mask, long body) throws Throwable {
            MemorySegment b = (MemorySegment) createSphere.invokeExact(
                    sphere(arena, 0.0, 0.0, 0.0, radius));
            setGroups.invokeExact(b, mask);
            MemorySegment built = (MemorySegment) colliderBuild.invokeExact(b);
            return body == 0L ? (long) insertCollider.invokeExact(world, built)
                              : (long) insertWithParent.invokeExact(world, built, body);
        }
    }

    static MethodHandle down(Linker linker, SymbolLookup lib, String name, FunctionDescriptor fd) {
        return linker.downcallHandle(lib.find(name).orElseThrow(), fd);
    }

    static MemorySegment vec(Arena arena, double x, double y, double z) {
        MemorySegment v = arena.allocate(VEC3);
        v.set(C_DOUBLE, 0L, x);
        v.set(C_DOUBLE, 8L, y);
        v.set(C_DOUBLE, 16L, z);
        return v;
    }

    static MemorySegment groups(Arena arena, int memberships, int filter) {
        MemorySegment g = arena.allocate(GROUPS);
        g.set(JAVA_INT, 0L, memberships);
        g.set(JAVA_INT, 4L, filter);
        return g;
    }

    static MemorySegment shape(Arena arena, int type, double a, double b, double c) {
        MemorySegment s = arena.allocate(SHAPE);
        s.set(JAVA_INT, 0L, type);
        s.set(C_DOUBLE, 8L, a);
        s.set(C_DOUBLE, 16L, b);
        s.set(C_DOUBLE, 24L, c);
        return s;
    }

    static MemorySegment sphere(Arena arena, double cx, double cy, double cz, double radius) {
        MemorySegment s = arena.allocate(SPHERE);
        s.set(C_DOUBLE, 0L, cx);
        s.set(C_DOUBLE, 8L, cy);
        s.set(C_DOUBLE, 16L, cz);
        s.set(C_DOUBLE, 24L, radius);
        return s;
    }

    static MemorySegment bool(Arena arena, boolean value) {
        MemorySegment b = arena.allocate(BOOL);
        b.set(JAVA_BYTE, 0L, (byte) (value ? 1 : 0));
        return b;
    }
}"##;

const FLT_SCENE_RUST: &str = r##"// ⟦从 Rust 宿主运行的过滤场景。组和查询过滤器是按值|The filtering scene from a Rust host. Groups and query filters are structs⟧
// ⟦传递的结构体，所以它们的布局在这里声明，而不是猜测。|passed by value, so their layouts are declared here, not guessed.⟧
use core::ffi::c_char;

const TEAM_A: u32 = 0x1; // ⟦玩家及其子弹|the player and its bullets⟧
const TEAM_B: u32 = 0x2; // ⟦队友|teammates⟧
const WORLD: u32 = 0x4; // ⟦关卡几何与道具|level geometry and props⟧
const GATE: u32 = 0x8; // ⟦触发体积|trigger volumes⟧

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
struct InteractionGroupsDesc {
    memberships: u32,
    filter: u32,
}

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
struct Sphere {
    center: Vec3,
    radius: f64,
}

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
struct ColliderBuilderHandle {
    _private: [u8; 0],
}
struct ColliderMemHandle {
    _private: [u8; 0],
}

unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn world_step(world: *mut WorldHandle, delta_seconds: f64);
    fn last_error_code() -> u32;
    fn last_error_message() -> *const c_char;

    fn collider_builder_create_ex(shape_desc: ShapeDesc) -> *mut ColliderBuilderHandle;
    fn collider_builder_create_sphere(sphere: Sphere) -> *mut ColliderBuilderHandle;
    fn collider_builder_set_collision_groups(
        builder: *mut ColliderBuilderHandle,
        groups: InteractionGroupsDesc,
    );
    fn collider_builder_set_sensor(builder: *mut ColliderBuilderHandle, sensor: Bool);
    fn collider_builder_build(builder: *mut ColliderBuilderHandle) -> *mut ColliderMemHandle;
    fn world_insert_collider(
        world: *mut WorldHandle,
        memory_handle: *mut ColliderMemHandle,
    ) -> u64;
    fn world_insert_collider_with_parent(
        world: *mut WorldHandle,
        memory_handle: *mut ColliderMemHandle,
        parent: u64,
    ) -> u64;
    fn world_set_collision_enabled(
        world: *mut WorldHandle,
        collider1: u64,
        collider2: u64,
        enabled: Bool,
    );

    fn rigid_body_builder_create(status: u32) -> *mut RigidBodyBuilderHandle;
    fn rigid_body_builder_set_translation(
        builder: *mut RigidBodyBuilderHandle,
        translation: Vec3,
    );
    fn rigid_body_builder_set_linvel(builder: *mut RigidBodyBuilderHandle, linvel: Vec3);
    fn rigid_body_builder_build(builder: *mut RigidBodyBuilderHandle) -> *mut RigidBodyMemHandle;
    fn world_insert_rigid_body(world: *mut WorldHandle, built: *mut RigidBodyMemHandle) -> u64;

    fn rigid_body_get_translation_out(
        world: *const WorldHandle,
        handle: u64,
        out_translation: *mut Vec3,
    );
    fn query_intersect_sphere(
        world: *const WorldHandle,
        sphere: Sphere,
        filter: QueryFilterDesc,
        out_handles: *mut u64,
        capacity: u32,
    ) -> u32;
}

fn groups(memberships: u32, filter: u32) -> InteractionGroupsDesc {
    InteractionGroupsDesc {
        memberships,
        filter,
    }
}

fn zero_filter() -> QueryFilterDesc {
    QueryFilterDesc {
        flags: 0,
        groups: groups(0, 0),
        use_groups: Bool { _0: 0 },
        exclude_collider: 0,
        use_exclude_collider: Bool { _0: 0 },
        exclude_rigid_body: 0,
        use_exclude_rigid_body: Bool { _0: 0 },
    }
}

unsafe fn falling_body(
    world: *mut WorldHandle,
    x: f64,
    y: f64,
    z: f64,
    vx: f64,
    vy: f64,
    vz: f64,
) -> u64 {
    let b = rigid_body_builder_create(0); // ⟦BodyStatus_Dynamic|BodyStatus_Dynamic⟧
    rigid_body_builder_set_translation(b, Vec3 { x, y, z });
    rigid_body_builder_set_linvel(b, Vec3 { x: vx, y: vy, z: vz });
    world_insert_rigid_body(world, rigid_body_builder_build(b))
}

unsafe fn ball_on(
    world: *mut WorldHandle,
    radius: f64,
    mask: InteractionGroupsDesc,
    body: u64,
) -> u64 {
    let b = collider_builder_create_sphere(Sphere {
        center: Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        },
        radius,
    });
    collider_builder_set_collision_groups(b, mask);
    let built = collider_builder_build(b);
    if body == 0 {
        world_insert_collider(world, built)
    } else {
        world_insert_collider_with_parent(world, built, body)
    }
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

        // ⟦世界：一个静态长方体，顶面为 y = 0.1。|The world: one static cuboid whose top face is y = 0.1.⟧
        let floor_builder = collider_builder_create_ex(ShapeDesc {
            shape_type: 1, // ⟦ShapeType_Cuboid|ShapeType_Cuboid⟧
            a: 20.0,
            b: 0.1,
            c: 20.0,
            d: 0.0,
        });
        collider_builder_set_collision_groups(
            floor_builder,
            groups(WORLD, TEAM_A | TEAM_B | WORLD),
        );
        world_insert_collider(world, collider_builder_build(floor_builder));

        // ⟦玩家：落到世界上。|Player: falls onto the world.⟧
        let player = falling_body(world, 3.0, 1.0, 0.0, 0.0, 0.0, 0.0);
        ball_on(
            world,
            0.5,
            groups(TEAM_A, WORLD | TEAM_B | GATE),
            player,
        );

        // ⟦传感器：玩家生成在它内部。它的掩码接受玩家，所以|Sensor: the player spawns inside it. Its masks admit the player, so⟧
        // ⟦只有传感器标志让它不产生推力；它仍然报告重叠。|only the sensor flag keeps it from pushing; it still reports overlaps.⟧
        let gate_builder = collider_builder_create_sphere(Sphere {
            center: Vec3 {
                x: 3.0,
                y: 1.0,
                z: 0.0,
            },
            radius: 1.5,
        });
        collider_builder_set_sensor(gate_builder, Bool { _0: 1 });
        collider_builder_set_collision_groups(gate_builder, groups(GATE, TEAM_A));
        let gate = world_insert_collider(world, collider_builder_build(gate_builder));

        // ⟦队友：TEAM_B，站在子弹的路径上。|Teammate: TEAM_B, standing in the bullet's path.⟧
        let mate = falling_body(world, 0.0, 1.0, 4.0, 0.0, 0.0, 0.0);
        ball_on(world, 0.5, groups(TEAM_B, WORLD | TEAM_A), mate);

        // ⟦子弹：TEAM_A，只接受世界。它和队友|Bullet: TEAM_A, admitting only the world. It and the teammate share⟧
        // ⟦在两个方向上都没有共同接受的位，所以它会穿过队友。|no admitted bit in either direction, so it passes through the mate.⟧
        let bullet = falling_body(world, 0.0, 1.0, 8.0, 0.0, 0.0, -20.0);
        ball_on(world, 0.05, groups(TEAM_A, WORLD), bullet);

        // ⟦两个掩码确实互相接受的道具。|Two props whose masks do admit each other.⟧
        let prop_a = falling_body(world, -6.0, 5.0, 0.0, 0.0, 0.0, 0.0);
        let prop_a_collider = ball_on(world, 0.5, groups(WORLD, WORLD), prop_a);

        let prop_b_builder = collider_builder_create_sphere(Sphere {
            center: Vec3 {
                x: -6.0,
                y: 2.0,
                z: 0.0,
            },
            radius: 0.5,
        });
        collider_builder_set_collision_groups(prop_b_builder, groups(WORLD, WORLD));
        let prop_b_collider = world_insert_collider(world, collider_builder_build(prop_b_builder));

        // ⟦显式排除：道具 A 穿过道具 B 落到世界上。|The explicit exclusion: prop A drops through prop B onto the world.⟧
        world_set_collision_enabled(world, prop_a_collider, prop_b_collider, Bool { _0: 0 });

        for _ in 0..120 {
            world_step(world, 1.0 / 60.0);
        }

        let (mut p, mut mate_p, mut bullet_p, mut prop_p) = (
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        rigid_body_get_translation_out(world, player, &mut p);
        rigid_body_get_translation_out(world, mate, &mut mate_p);
        rigid_body_get_translation_out(world, bullet, &mut bullet_p);
        rigid_body_get_translation_out(world, prop_a, &mut prop_p);
        println!(
            "player y {:.3}  teammate x {:.3}  bullet z {:.3}  prop y {:.3}",
            p.y, mate_p.x, bullet_p.z, prop_p.y
        );

        // ⟦以传感器为中心的探测：三次命中，每次排除后剩两次。|A probe centred on the sensor: three hits, then two after each removal.⟧
        let probe = Sphere {
            center: Vec3 {
                x: 3.0,
                y: 1.0,
                z: 0.0,
            },
            radius: 2.0,
        };
        let mut hits = [0u64; 8];

        let all = query_intersect_sphere(world, probe, zero_filter(), hits.as_mut_ptr(), 8);
        let no_sensor = query_intersect_sphere(
            world,
            probe,
            QueryFilterDesc {
                flags: 8, // ⟦丢弃传感器|drop sensors⟧
                ..zero_filter()
            },
            hits.as_mut_ptr(),
            8,
        );
        let no_body = query_intersect_sphere(
            world,
            probe,
            QueryFilterDesc {
                exclude_rigid_body: player,
                use_exclude_rigid_body: Bool { _0: 1 },
                ..zero_filter()
            },
            hits.as_mut_ptr(),
            8,
        );
        let no_collider = query_intersect_sphere(
            world,
            probe,
            QueryFilterDesc {
                exclude_collider: gate,
                use_exclude_collider: Bool { _0: 1 },
                ..zero_filter()
            },
            hits.as_mut_ptr(),
            8,
        );

        println!(
            "probe: all {}, no sensors {}, no player body {}, no sensor collider {}",
            all, no_sensor, no_body, no_collider
        );

        // ⟦已禁用的配对仍然是两次命中：这里的排除按调用生效。|The disabled pair is still two hits: exclusion here is per call.⟧
        let prop_probe = Sphere {
            center: Vec3 {
                x: -6.0,
                y: 2.0,
                z: 0.0,
            },
            radius: 2.0,
        };
        let props_all =
            query_intersect_sphere(world, prop_probe, zero_filter(), hits.as_mut_ptr(), 8);
        let props_one_less = query_intersect_sphere(
            world,
            prop_probe,
            QueryFilterDesc {
                exclude_collider: prop_b_collider,
                use_exclude_collider: Bool { _0: 1 },
                ..zero_filter()
            },
            hits.as_mut_ptr(),
            8,
        );

        println!(
            "props: with the disabled pair {}, after excluding prop B {}",
            props_all, props_one_less
        );

        println!("last error {}", last_error_code());
        world_destroy(world);
    }
}
// ⟦构建：cargo build --release -p mps-jni|build: cargo build --release -p mps-jni⟧
//        ⟦rustc filters.rs --edition 2024 -L target/release -lmps|rustc filters.rs --edition 2024 -L target/release -lmps⟧"##;

/// Collision filtering and layers — one scene with teams, a query-only sensor,
/// a pair switched off by hand and a query filter that subtracts a collider or
/// a rigid body.
///
/// The prose is in `i18n/locales/*.ftl` (`flt-*`); every C symbol below is
/// declared in `crates/mps-core/include/rigid_body.h`, and every Java name is
/// the published JNI surface in `crates/mps-jni`.
pub fn CollisionFilterTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-filters", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("flt-tag") } }
                h1 { class: "page-title", { t!("flt-title") } }
                p { class: "page-desc", { t!("flt-desc") } }
            }
            div { class: "page-index", "T·12" }
        }

        p { class: "p-lead", { t!("flt-intro") } }

        // ── 1. The mask pair ────────────────────────────────────────────
        div { class: "section-card",
            h2 { class: "section-heading", { t!("flt-s1-title") } }
            p { class: "p-lead", { t!("flt-s1-lead") } }
            p { class: "p-muted", { t!("flt-s1-test") } }

            div { class: "code-block",
                pre { code { { crate::code_loc::loc(FLT_GROUPS_C) } } }
            }

            p { class: "p-muted", { t!("flt-s1-default") } }
            p { class: "p-muted", { t!("flt-s1-noread") } }

            div { class: "callout-note",
                p { { t!("flt-s1-java") } }
            }
        }

        // ── 2. Collision groups, solver groups, the pair switch ─────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("flt-s2-title") } }
            p { class: "p-lead", { t!("flt-s2-lead") } }

            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("flt-s2-col-layer") } }
                        th { { t!("flt-s2-col-gates") } }
                        th { { t!("flt-s2-col-still") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("flt-s2-r1-layer") } }
                            td { { t!("flt-s2-r1-gates") } }
                            td { { t!("flt-s2-r1-still") } }
                        }
                        tr {
                            td { { t!("flt-s2-r2-layer") } }
                            td { { t!("flt-s2-r2-gates") } }
                            td { { t!("flt-s2-r2-still") } }
                        }
                        tr {
                            td { { t!("flt-s2-r3-layer") } }
                            td { { t!("flt-s2-r3-gates") } }
                            td { { t!("flt-s2-r3-still") } }
                        }
                    }
                }
            }

            div { class: "code-block",
                pre { code { { crate::code_loc::loc(FLT_SOLVER_C) } } }
            }

            p { class: "p-note", { t!("flt-s2-note") } }
        }

        // ── 3. Sensors ──────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("flt-s3-title") } }
            p { class: "p-lead", { t!("flt-s3-lead") } }

            div { class: "code-block",
                pre { code { { crate::code_loc::loc(FLT_SENSOR_C) } } }
            }

            p { class: "p-muted", { t!("flt-s3-graph") } }

            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("flt-s3-col-bit") } }
                        th { { t!("flt-s3-col-sees") } }
                    } }
                    tbody {
                        tr {
                            td { "1" }
                            td { { t!("flt-s3-flag-1") } }
                        }
                        tr {
                            td { "2" }
                            td { { t!("flt-s3-flag-2") } }
                        }
                        tr {
                            td { "4" }
                            td { { t!("flt-s3-flag-4") } }
                        }
                        tr {
                            td { "8" }
                            td { { t!("flt-s3-flag-8") } }
                        }
                        tr {
                            td { "16" }
                            td { { t!("flt-s3-flag-16") } }
                        }
                    }
                }
            }

            p { class: "p-muted", { t!("flt-s3-query") } }

            div { class: "code-block",
                pre { code { { crate::code_loc::loc(FLT_PROBE_C) } } }
            }

            p { class: "p-muted", { t!("flt-s3-noread") } }

            div { class: "callout-note",
                p { { t!("flt-s3-java") } }
            }
        }

        // ── 4. One pair off, and the query filter ───────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("flt-s4-title") } }
            p { class: "p-lead", { t!("flt-s4-lead") } }

            div { class: "code-block",
                pre { code { { crate::code_loc::loc(FLT_PAIR_C) } } }
            }

            p { class: "p-muted", { t!("flt-s4-nobinding") } }
            p { class: "p-muted", { t!("flt-s4-queries") } }

            div { class: "code-block",
                pre { code { { crate::code_loc::loc(FLT_QUERY_C) } } }
            }

            p { class: "p-muted", { t!("flt-s4-one") } }

            div { class: "callout-note",
                p { { t!("flt-s4-java") } }
            }

            div { class: "code-block",
                pre { code { { crate::code_loc::loc(FLT_QUERY_JAVA) } } }
            }
        }

        // ── 5. The complete scene ───────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("flt-s5-title") } }
            p { class: "p-lead", { t!("flt-s5-lead") } }
            p { class: "p-muted", { t!("flt-s5-groups") } }
            p { class: "p-muted", { t!("flt-s5-what") } }

            // jni omitted: mps-jni exports no world_set_collision_enabled, so the
            // explicit pair switch this scene teaches has no Java binding.
            div { class: "code-lang-group",
                pre { "data-lang": "c", code { { crate::code_loc::loc(FLT_SCENE_C) } } }
                pre { "data-lang": "ffm", code { { crate::code_loc::loc(FLT_SCENE_FFM) } } }
                pre { "data-lang": "rust", code { { crate::code_loc::loc(FLT_SCENE_RUST) } } }
            }
        }

        }
    }
}
