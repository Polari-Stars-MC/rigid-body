use dioxus::prelude::*;
use dioxus_i18n::t;

// The code lives in module-level constants, not in `rsx!` string literals: a
// literal inside `rsx!` is parsed as a format string, so the braces in Java and
// C would start an interpolation. Interpolating the constant as an expression
// renders the text verbatim.

const CQ_LOOP_C: &str = r##"/* ⟦一个宿主循环：240 Hz 步进，每第四步一个命令帧。|One host loop: 240 Hz steps, a command frame every fourth step.⟧ */
uint32_t i0 = 0, i2 = 2;                 /* ⟦arena 索引，通过句柄映射解析|arena indices, resolved through the handle map⟧ */
for (uint32_t step = 0; step < steps; ++step) {
    if (step % 4 == 0) {                 /* ⟦60 Hz 命令帧|the 60 Hz command frame⟧ */
        ring_push(base, CommandType_SetVelocity, i0, 0.0, 5.0, 0.0);
        ring_push(base, CommandType_AddForce, i2, 0.0, 480.0, 0.0);
    }
    world_step(world, 1.0 / 240.0);      /* ⟦开始时排空，然后积分|drain at the start, then integrate⟧ */
}"##;

const CQ_MAIN_C: &str = r##"/* ⟦command_ring.c — 一个 60 Hz 命令帧、四个 240 Hz 步、三种命令类型。|command_ring.c — one 60 Hz command frame, four 240 Hz steps, three command types.⟧
 ⟦*|*⟧
 * ⟦构建（在仓库根目录）：|Build (from the repository root):⟧
 *   ⟦cc command_ring.c -I crates/mps-core/include -L target/release -lmps -o command_ring|cc command_ring.c -I crates/mps-core/include -L target/release -lmps -o command_ring⟧
 ⟦*|*⟧
 * ⟦MPS_CORE_* 名称来自生成的 rigid_body.h。arena 头文件|MPS_CORE_* names come from the generated rigid_body.h. The arena header⟧
 * ⟦偏移来自协议（mps_arena::header，也导出为|offsets are the protocol's (mps_arena::header, also exported as⟧
 * ⟦mps-unsafe 的 HEADER_*_OFFSET）；它们在此只命名一次，因此本文件只需|HEADER_*_OFFSET by mps-unsafe); they are named once here so this file needs a⟧
 * ⟦一个 include。|single include.⟧
 */
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rigid_body.h"

/* ⟦Arena 头字：除非注释写明 u64，否则为 u32。|Arena header words: u32 unless the comment says u64.⟧ */
enum {
    OFF_FLAGS = 12,               /* ⟦位 0..16 为 arena 标志，16..32 为主机协议|bits 0..16 arena flags, 16..32 host protocol⟧ */
    OFF_CMD_WRITE = 44,           /* ⟦命令写索引 / 待处理计数|command write index / pending count⟧ */
    OFF_BODY_SLOT_STRIDE = 48,    /* ⟦每个刚体热槽的字节数|bytes per body hot slot⟧ */
    OFF_CMD_SLOT_STRIDE = 56,     /* ⟦每个命令槽的字节数（v3 中为 64）|bytes per command slot (64 in v3)⟧ */
    OFF_HANDLE_MAP = 64,          /* ⟦u64：索引 -> 句柄映射的偏移|u64: offset of the index -> handle map⟧ */
    OFF_CMD_RING = 96,            /* ⟦u64：命令环的偏移|u64: offset of the command ring⟧ */
    OFF_CMD_REJECTED = 124,       /* ⟦累计被拒绝命令计数器|cumulative rejected-command counter⟧ */
    OFF_BODY_SLOTS = 152          /* ⟦u64：发布的刚体槽基址|u64: published base of the body slots⟧ */
};

/* ⟦刚体热槽：pos 8..32、linvel 32..56、angvel 56..80。|Body hot slot: pos 8..32, linvel 32..56, angvel 56..80.⟧ */
enum { OFF_SLOT_LINVEL_Y = 40 };

static void die(const char *what) {
    fprintf(stderr, "command ring: %s (error code %u)\n", what, last_error_code());
    exit(1);
}

static uint32_t hdr_u32(const unsigned char *base, size_t off) {
    uint32_t value;
    memcpy(&value, base + off, sizeof value);
    return value;
}

static uint64_t hdr_u64(const unsigned char *base, size_t off) {
    uint64_t value;
    memcpy(&value, base + off, sizeof value);
    return value;
}

/* ⟦填好一个命令槽，然后通过索引递增发布它。该递增是|Complete one command slot, then publish it with the index bump. The bump is⟧
 * ⟦发布操作，因此它之前必须写完全部槽字节。|the release, so every slot byte above must be written before it.⟧ */
static void ring_push(unsigned char *base, uint32_t type, uint32_t body,
                      double a0, double a1, double a2) {
    const uint32_t index = hdr_u32(base, OFF_CMD_WRITE);
    const size_t stride = hdr_u32(base, OFF_CMD_SLOT_STRIDE);
    unsigned char *slot = base + (size_t)hdr_u64(base, OFF_CMD_RING) + (size_t)index * stride;
    const double args[3] = {a0, a1, a2};

    memcpy(slot + MPS_CORE_CMD_OFF_TYPE, &type, sizeof type);
    memcpy(slot + MPS_CORE_CMD_OFF_BODY, &body, sizeof body);
    for (size_t axis = 0; axis < 3; ++axis)
        memcpy(slot + MPS_CORE_CMD_OFF_ARG0 + axis * MPS_CORE_CMD_ARG_STRIDE,
               &args[axis], sizeof args[axis]);

    atomic_store_explicit((_Atomic uint32_t *)(base + OFF_CMD_WRITE), index + 1,
                          memory_order_release);
}

static RigidBodyHandleRaw make_body(struct WorldHandle *world, double x) {
    struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(BodyStatus_Dynamic);
    if (!builder) die("rigid_body_builder_create");
    rigid_body_builder_set_translation(builder, (struct Vec3){x, 0.0, 0.0});
    rigid_body_builder_set_additional_mass(builder, 1.0);   /* ⟦1 kg，无碰撞体|1 kg, no collider⟧ */
    RigidBodyHandleRaw handle = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    if (handle == 0) die("world_insert_rigid_body");
    return handle;
}

int main(void) {
    struct WorldHandle *world = world_create((struct Vec3){0.0, 0.0, 0.0});
    if (!world) die("world_create");

    const RigidBodyHandleRaw handles[3] = {
        make_body(world, 0.0), make_body(world, 2.0), make_body(world, 4.0)
    };

    /* ⟦每个容量都必须大于零。两个 out 参数是可选的：|Every capacity has to be above zero. The two out-parameters are optional:⟧
     * ⟦描述符是宿主映射时唯一需要的调用。|the descriptor is the one call a host maps with.⟧ */
    if (!world_create_shared_arena(world, 8, 8, 8, 64, NULL, NULL)._0)
        die("world_create_shared_arena");

    uint64_t descriptor[3];
    if (world_shared_arena_descriptor(world, descriptor, 3) != 3) die("descriptor");
    unsigned char *base = (unsigned char *)(uintptr_t)descriptor[0];
    if (hdr_u32(base, OFF_FLAGS) & MPS_CORE_ARENA_FLAG_SEGMENTED)
        die("segmented arena: map the segments instead");

    /* ⟦握手，在第一条命令前执行一次。|Handshake, once, before the first command.⟧ */
    uint32_t flags = hdr_u32(base, OFF_FLAGS);
    const uint32_t host_bits = MPS_CMD_PROTOCOL_VERSION << MPS_CMD_HOST_PROTOCOL_SHIFT;
    flags = (flags & ((1u << MPS_CMD_HOST_PROTOCOL_SHIFT) - 1u)) | host_bits;
    memcpy(base + OFF_FLAGS, &flags, sizeof flags);

    /* ⟦一个 60 Hz 命令帧：三条命令、三种命令类型。|One 60 Hz command frame: three commands, three command types.⟧ */
    ring_push(base, CommandType_SetVelocity, 0, 0.0, 5.0, 0.0);
    ring_push(base, CommandType_ApplyImpulse, 1, 0.0, 2.0, 0.0);
    ring_push(base, CommandType_AddForce, 2, 0.0, 480.0, 0.0);

    for (int step = 0; step < 4; ++step)     /* ⟦四个 240 Hz 步 = 一个 1/60 s 帧|four 240 Hz steps = one 1/60 s frame⟧ */
        world_step(world, 1.0 / 240.0);

    /* ⟦arena 索引是位置而非句柄：证明映射仍指向|An arena index is a position, not a handle: prove the map still names the⟧
     * ⟦本场景插入的刚体，再信任索引 0、1、2。|bodies this scene inserted before trusting indices 0, 1 and 2.⟧ */
    const uint64_t map = hdr_u64(base, OFF_HANDLE_MAP);
    if (map == 0) die("no body handle map");
    for (uint32_t index = 0; index < 3; ++index) {
        uint64_t mapped;
        memcpy(&mapped, base + (size_t)map + (size_t)index * 8, sizeof mapped);
        if (mapped != handles[index]) die("arena index no longer matches insert order");
    }

    const uint64_t body_slots = hdr_u64(base, OFF_BODY_SLOTS);
    const size_t body_stride = hdr_u32(base, OFF_BODY_SLOT_STRIDE);
    const double expected[3] = {5.0, 2.0, 2.0};
    for (uint32_t index = 0; index < 3; ++index) {
        double from_slot;
        memcpy(&from_slot, base + (size_t)body_slots + (size_t)index * body_stride +
                              OFF_SLOT_LINVEL_Y, sizeof from_slot);

        struct Vec3 from_abi;
        rigid_body_get_linvel_out(world, handles[index], &from_abi);   /* ⟦第二条路径|second path⟧ */
        if (from_slot != from_abi.y) die("hot slot and rigid_body_get_linvel_out disagree");

        printf("body%u linvel.y = %.6f (expected %.0f)\n", index, from_slot, expected[index]);
        if (from_slot < expected[index] - 1e-9 || from_slot > expected[index] + 1e-9)
            die("velocity mismatch");
    }

    const uint32_t rejected = hdr_u32(base, OFF_CMD_REJECTED);
    if (rejected != world_get_shared_arena_rejected_commands(world))
        die("rejected counter reads differently through the ABI");
    printf("rejected commands: %u\n", rejected);
    if (rejected != 0) die("a command was rejected; read last_error_message");

    world_destroy_shared_arena(world);
    world_destroy(world);
    puts("command ring ok");
    return 0;
}"##;

const CQ_MAIN_JNI: &str = r##"// ⟦CommandRing.java — 通过已发布 JNI 接口的同一帧。|CommandRing.java — the same frame through the published JNI surface.⟧
// ⟦MPSNative.java 已声明此处用到的每个调用：|MPSNative.java already declares every call used here:⟧
//   ⟦boolean worldCreateSharedArena(long, int, int, int, int, long, long)|boolean worldCreateSharedArena(long, int, int, int, int, long, long)⟧
//   ⟦int     worldArenaDescriptor(long, long, int)|int     worldArenaDescriptor(long, long, int)⟧
//   ⟦int     worldArenaRejectedCommands(long)|int     worldArenaRejectedCommands(long)⟧
//   ⟦long    worldCreate(double, double, double) / void worldStep(long, double)|long    worldCreate(double, double, double) / void worldStep(long, double)⟧
//   ⟦long    rigidBodyBuilderCreate(int) / long rigidBodyBuilderBuild(long)|long    rigidBodyBuilderCreate(int) / long rigidBodyBuilderBuild(long)⟧
//   ⟦void    rigidBodyBuilderSetTranslation(long, double, double, double)|void    rigidBodyBuilderSetTranslation(long, double, double, double)⟧
//   ⟦void    rigidBodyBuilderSetAdditionalMass(long, double)|void    rigidBodyBuilderSetAdditionalMass(long, double)⟧
//   ⟦long    worldInsertRigidBody(long, long)|long    worldInsertRigidBody(long, long)⟧
//   ⟦void    rigidBodyGetLinvelOut(long, long, long) / int abiLastErrorCode()|void    rigidBodyGetLinvelOut(long, long, long) / int abiLastErrorCode()⟧
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class CommandRing {
    private static final int DYNAMIC = 0;             // ⟦BodyStatus_Dynamic|BodyStatus_Dynamic⟧
    // ⟦Arena 头字：除非注释另有说明，否则为 u32。|Arena header words: u32 unless the comment says otherwise.⟧
    private static final int OFF_FLAGS = 12, OFF_CMD_WRITE = 44, OFF_BODY_SLOT_STRIDE = 48,
            OFF_CMD_SLOT_STRIDE = 56, OFF_HANDLE_MAP = 64, OFF_CMD_RING = 96,
            OFF_CMD_REJECTED = 124, OFF_BODY_SLOTS = 152, OFF_SLOT_LINVEL_Y = 40;
    private static final int PROTOCOL_SHIFT = 16, PROTOCOL_VERSION = 3;
    private static final int ADD_FORCE = 0, SET_VELOCITY = 2, APPLY_IMPULSE = 4;

    public static void main(String[] args) {
        System.load(args[0]);

        long world = worldCreate(0, 0, 0);             // ⟦零重力|zero gravity⟧
        if (world == 0) throw new IllegalStateException("world: " + abiLastErrorCode());
        long[] handles = { body(world, 0), body(world, 2), body(world, 4) };

        try (Arena arena = Arena.ofConfined()) {
            if (!worldCreateSharedArena(world, 8, 8, 8, 64, 0, 0))
                throw new IllegalStateException("arena: " + abiLastErrorCode());

            MemorySegment out = arena.allocate(24);    // ⟦[address, size, epoch]|[address, size, epoch]⟧
            if (worldArenaDescriptor(world, out.address(), 3) != 3)
                throw new IllegalStateException("descriptor: " + abiLastErrorCode());
            MemorySegment a = MemorySegment.ofAddress(out.get(ValueLayout.JAVA_LONG, 0))
                    .reinterpret(out.get(ValueLayout.JAVA_LONG, 8));

            a.set(ValueLayout.JAVA_INT, OFF_FLAGS,      // ⟦握手，一次|handshake, once⟧
                    a.get(ValueLayout.JAVA_INT, OFF_FLAGS)
                            | (PROTOCOL_VERSION << PROTOCOL_SHIFT));

            command(a, SET_VELOCITY, 0, 0, 5, 0);
            command(a, APPLY_IMPULSE, 1, 0, 2, 0);
            command(a, ADD_FORCE, 2, 0, 480, 0);

            for (int step = 0; step < 4; step++) worldStep(world, 1.0 / 240.0);

            long map = a.get(ValueLayout.JAVA_LONG, OFF_HANDLE_MAP);
            long slots = a.get(ValueLayout.JAVA_LONG, OFF_BODY_SLOTS);
            int stride = a.get(ValueLayout.JAVA_INT, OFF_BODY_SLOT_STRIDE);
            MemorySegment velocity = arena.allocate(24);           // ⟦Vec3 out 参数|Vec3 out-parameter⟧
            double[] expected = { 5.0, 2.0, 2.0 };
            for (int i = 0; i < 3; i++) {
                if (a.get(ValueLayout.JAVA_LONG, map + 8L * i) != handles[i])
                    throw new IllegalStateException("arena index drifted at " + i);

                double vy = a.get(ValueLayout.JAVA_DOUBLE,
                        slots + (long) i * stride + OFF_SLOT_LINVEL_Y);
                rigidBodyGetLinvelOut(world, handles[i], velocity.address());
                if (vy != velocity.get(ValueLayout.JAVA_DOUBLE, 8))
                    throw new IllegalStateException("slot and ABI disagree at " + i);

                System.out.printf("body%d linvel.y = %.6f (expected %.0f)%n", i, vy, expected[i]);
                if (Math.abs(vy - expected[i]) > 1e-9)
                    throw new IllegalStateException("velocity mismatch at " + i);
            }

            int rejected = a.get(ValueLayout.JAVA_INT, OFF_CMD_REJECTED);
            if (rejected != worldArenaRejectedCommands(world))
                throw new IllegalStateException("rejected counter mismatch");
            System.out.printf("rejected commands: %d%n", rejected);

            // ⟦在此之前停止访问 `a`：映射随 arena 一起消失。|Stop touching `a` before this: the mapping dies with the arena.⟧
            worldDestroySharedArena(world);
        }
        worldDestroy(world);
        System.out.println("command ring ok");
    }

    private static long body(long world, double x) {
        long builder = rigidBodyBuilderCreate(DYNAMIC);
        rigidBodyBuilderSetTranslation(builder, x, 0, 0);
        rigidBodyBuilderSetAdditionalMass(builder, 1.0);           // ⟦1 kg，无碰撞体|1 kg, no collider⟧
        long handle = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
        if (handle == 0) throw new IllegalStateException("insert: " + abiLastErrorCode());
        return handle;
    }

    private static void command(MemorySegment a, int type, int body,
                                double a0, double a1, double a2) {
        int index = a.get(ValueLayout.JAVA_INT, OFF_CMD_WRITE);
        long slot = a.get(ValueLayout.JAVA_LONG, OFF_CMD_RING)
                + (long) index * a.get(ValueLayout.JAVA_INT, OFF_CMD_SLOT_STRIDE);
        a.set(ValueLayout.JAVA_INT, slot, type);                   // ⟦cmd_type 位于 0|cmd_type at 0⟧
        a.set(ValueLayout.JAVA_INT, slot + 4, body);               // ⟦body_index 位于 4|body_index at 4⟧
        a.set(ValueLayout.JAVA_DOUBLE, slot + 8, a0);              // ⟦a0 位于 8|a0 at 8⟧
        a.set(ValueLayout.JAVA_DOUBLE, slot + 16, a1);             // ⟦a1 位于 16|a1 at 16⟧
        a.set(ValueLayout.JAVA_DOUBLE, slot + 24, a2);             // ⟦a2 位于 24|a2 at 24⟧
        a.set(ValueLayout.JAVA_INT, OFF_CMD_WRITE, index + 1);     // ⟦发布命令|publish the command⟧
    }
}"##;

const CQ_MAIN_FFM: &str = r##"// ⟦CommandRingFfm.java — 通过 FFM 下调用的同一场景：无 JNI 包装。|CommandRingFfm.java — the same scene over FFM downcalls: no JNI wrapper.⟧
// ⟦mps-ffm 本身只回答探测（abi_version、abi_supports_arena）；|mps-ffm itself only answers the probes (abi_version, abi_supports_arena);⟧
// ⟦环入口是 mps-core 的 C 导出，通过 Linker 访问。|the ring entries are the mps-core C exports, reached through the Linker.⟧
import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;

import static java.lang.foreign.ValueLayout.*;

public final class CommandRingFfm {
    private static final Linker LINKER = Linker.nativeLinker();
    private static final MemoryLayout VEC3 =
            MemoryLayout.structLayout(JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE);
    private static final int OFF_FLAGS = 12, OFF_CMD_WRITE = 44, OFF_BODY_SLOT_STRIDE = 48,
            OFF_CMD_SLOT_STRIDE = 56, OFF_HANDLE_MAP = 64, OFF_CMD_RING = 96,
            OFF_CMD_REJECTED = 124, OFF_BODY_SLOTS = 152, OFF_SLOT_LINVEL_Y = 40;
    private static final int PROTOCOL_SHIFT = 16, PROTOCOL_VERSION = 3;
    private static SymbolLookup mps;

    public static void main(String[] args) throws Throwable {
        mps = SymbolLookup.libraryLookup(args[0], Arena.global());

        MethodHandle worldCreate = down("world_create", FunctionDescriptor.of(ADDRESS, VEC3));
        MethodHandle builderCreate = down("rigid_body_builder_create",
                FunctionDescriptor.of(ADDRESS, JAVA_INT));
        MethodHandle setTranslation = down("rigid_body_builder_set_translation",
                FunctionDescriptor.ofVoid(ADDRESS, VEC3));
        MethodHandle setMass = down("rigid_body_builder_set_additional_mass",
                FunctionDescriptor.ofVoid(ADDRESS, JAVA_DOUBLE));
        MethodHandle build = down("rigid_body_builder_build",
                FunctionDescriptor.of(ADDRESS, ADDRESS));
        MethodHandle insert = down("world_insert_rigid_body",
                FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
        // ⟦struct Bool 宽一字节，因此 JAVA_BYTE 正是返回宽度。|struct Bool is one byte wide, so JAVA_BYTE is the exact return width.⟧
        MethodHandle createArena = down("world_create_shared_arena",
                FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT, JAVA_INT, JAVA_INT,
                        JAVA_INT, ADDRESS, ADDRESS));
        MethodHandle descriptor = down("world_shared_arena_descriptor",
                FunctionDescriptor.of(JAVA_INT, ADDRESS, ADDRESS, JAVA_INT));
        MethodHandle step = down("world_step", FunctionDescriptor.ofVoid(ADDRESS, JAVA_DOUBLE));
        MethodHandle linvel = down("rigid_body_get_linvel_out",
                FunctionDescriptor.ofVoid(ADDRESS, JAVA_LONG, ADDRESS));
        MethodHandle rejected = down("world_get_shared_arena_rejected_commands",
                FunctionDescriptor.of(JAVA_INT, ADDRESS));
        MethodHandle destroyArena = down("world_destroy_shared_arena",
                FunctionDescriptor.ofVoid(ADDRESS));
        MethodHandle destroy = down("world_destroy", FunctionDescriptor.ofVoid(ADDRESS));

        try (Arena arena = Arena.ofConfined()) {
            MemorySegment world = (MemorySegment) worldCreate.invokeExact(vec(arena, 0, 0, 0));
            long[] handles = new long[3];
            for (int i = 0; i < 3; i++) {
                MemorySegment builder = (MemorySegment) builderCreate.invokeExact(0);   // ⟦Dynamic|Dynamic⟧
                setTranslation.invokeExact(builder, vec(arena, 2.0 * i, 0, 0));
                setMass.invokeExact(builder, 1.0);
                handles[i] = (long) insert.invokeExact(world,
                        (MemorySegment) build.invokeExact(builder));
            }

            byte created = (byte) createArena.invokeExact(world, 8, 8, 8, 64,
                    MemorySegment.NULL, MemorySegment.NULL);
            if (created == 0) throw new IllegalStateException("arena create");

            MemorySegment out = arena.allocate(24);        // ⟦[address, size, epoch]|[address, size, epoch]⟧
            if ((int) descriptor.invokeExact(world, out, 3) != 3)
                throw new IllegalStateException("descriptor");
            MemorySegment a = MemorySegment.ofAddress(out.get(JAVA_LONG, 0))
                    .reinterpret(out.get(JAVA_LONG, 8));
            a.set(JAVA_INT, OFF_FLAGS,                     // ⟦握手，一次|handshake, once⟧
                    a.get(JAVA_INT, OFF_FLAGS) | (PROTOCOL_VERSION << PROTOCOL_SHIFT));

            command(a, 2, 0, 0, 5, 0);      // ⟦SetVelocity|SetVelocity⟧
            command(a, 4, 1, 0, 2, 0);      // ⟦ApplyImpulse|ApplyImpulse⟧
            command(a, 0, 2, 0, 480, 0);    // ⟦AddForce|AddForce⟧
            for (int i = 0; i < 4; i++) step.invokeExact(world, 1.0 / 240.0);

            long map = a.get(JAVA_LONG, OFF_HANDLE_MAP);
            long slots = a.get(JAVA_LONG, OFF_BODY_SLOTS);
            int stride = a.get(JAVA_INT, OFF_BODY_SLOT_STRIDE);
            MemorySegment vec3 = arena.allocate(VEC3);
            for (int i = 0; i < 3; i++) {
                if (a.get(JAVA_LONG, map + 8L * i) != handles[i])
                    throw new IllegalStateException("arena index drifted at " + i);

                double vy = a.get(JAVA_DOUBLE, slots + (long) i * stride + OFF_SLOT_LINVEL_Y);
                linvel.invokeExact(world, handles[i], vec3);
                if (vy != vec3.get(JAVA_DOUBLE, 8))
                    throw new IllegalStateException("slot and ABI disagree at " + i);
                System.out.printf("body%d linvel.y = %.6f%n", i, vy);
            }

            int counted = (int) rejected.invokeExact(world);
            if (counted != a.get(JAVA_INT, OFF_CMD_REJECTED))
                throw new IllegalStateException("rejected counter mismatch");
            System.out.printf("rejected commands: %d%n", counted);

            destroyArena.invokeExact(world);    // ⟦从此处起停止访问 `a`|stop touching `a` from here⟧
            destroy.invokeExact(world);
        }
        System.out.println("command ring ok");
    }

    private static MethodHandle down(String name, FunctionDescriptor descriptor) {
        return LINKER.downcallHandle(mps.find(name).orElseThrow(), descriptor);
    }

    private static MemorySegment vec(Arena arena, double x, double y, double z) {
        MemorySegment v = arena.allocate(VEC3);
        v.set(JAVA_DOUBLE, 0, x);
        v.set(JAVA_DOUBLE, 8, y);
        v.set(JAVA_DOUBLE, 16, z);
        return v;
    }

    private static void command(MemorySegment a, int type, int body,
                                double a0, double a1, double a2) {
        int index = a.get(JAVA_INT, OFF_CMD_WRITE);
        long slot = a.get(JAVA_LONG, OFF_CMD_RING)
                + (long) index * a.get(JAVA_INT, OFF_CMD_SLOT_STRIDE);
        a.set(JAVA_INT, slot, type);
        a.set(JAVA_INT, slot + 4, body);
        a.set(JAVA_DOUBLE, slot + 8, a0);
        a.set(JAVA_DOUBLE, slot + 16, a1);
        a.set(JAVA_DOUBLE, slot + 24, a2);
        a.set(JAVA_INT, OFF_CMD_WRITE, index + 1);
    }
}"##;

const CQ_SCENE_OUT: &str = r##"body0 linvel.y = 5.000000 (expected 5)
body1 linvel.y = 2.000000 (expected 2)
body2 linvel.y = 2.000000 (expected 2)
rejected commands: 0
command ring ok"##;

const CQ_MAIN_RUST: &str = r##"// ⟦command_ring.rs - 从 Rust 对 C ABI 的同一帧。|command_ring.rs - the same frame against the C ABI from Rust.⟧
// ⟦rigid_body.h 发布命令槽偏移（MPS_CORE_CMD_*）；arena|rigid_body.h publishes the command slot offsets (MPS_CORE_CMD_*); the arena⟧
// ⟦头偏移来自协议（mps_arena::header），在此只命名一次。|header offsets are the protocol's (mps_arena::header), named here once.⟧
//
// ⟦构建：cargo build --release -p mps-jni|Build: cargo build --release -p mps-jni⟧
//        ⟦rustc command_ring.rs --edition 2024 -L target/release -lmps|rustc command_ring.rs --edition 2024 -L target/release -lmps⟧

use std::sync::atomic::{AtomicU32, Ordering};

#[derive(Clone, Copy)]
#[repr(C)]
struct Vec3 {
    x: f64,
    y: f64,
    z: f64,
}

#[derive(Clone, Copy)]
#[repr(C)]
struct Bool(u8);

#[repr(C)]
struct WorldHandle {
    _opaque: [u8; 0],
}

#[repr(C)]
struct RigidBodyBuilderHandle {
    _opaque: [u8; 0],
}

#[repr(C)]
struct RigidBodyMemHandle {
    _opaque: [u8; 0],
}

unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn world_step(world: *mut WorldHandle, dt: f64);
    fn last_error_code() -> u32;

    fn rigid_body_builder_create(status: u32) -> *mut RigidBodyBuilderHandle;
    fn rigid_body_builder_set_translation(builder: *mut RigidBodyBuilderHandle,
                                          translation: Vec3);
    fn rigid_body_builder_set_additional_mass(builder: *mut RigidBodyBuilderHandle, mass: f64);
    fn rigid_body_builder_build(builder: *mut RigidBodyBuilderHandle)
        -> *mut RigidBodyMemHandle;
    fn world_insert_rigid_body(world: *mut WorldHandle,
                               memory_handle: *mut RigidBodyMemHandle) -> u64;
    fn rigid_body_get_linvel_out(world: *const WorldHandle, handle: u64, out: *mut Vec3);

    fn world_create_shared_arena(world: *mut WorldHandle, max_bodies: u32,
                                 max_colliders: u32, max_events: u32, max_commands: u32,
                                 out_address: *mut u64, out_size: *mut u64) -> Bool;
    fn world_shared_arena_descriptor(world: *const WorldHandle, out: *mut u64,
                                     capacity: u32) -> u32;
    fn world_get_shared_arena_rejected_commands(world: *const WorldHandle) -> u32;
    fn world_destroy_shared_arena(world: *mut WorldHandle);
}

// ⟦Arena 头字：除非注释写明 u64，否则为 u32。|Arena header words: u32 unless the comment says u64.⟧
const OFF_FLAGS: usize = 12;             // ⟦位 0..16 为 arena 标志，16..32 为主机协议|bits 0..16 arena flags, 16..32 host protocol⟧
const OFF_CMD_WRITE: usize = 44;         // ⟦命令写索引 / 待处理计数|command write index / pending count⟧
const OFF_BODY_SLOT_STRIDE: usize = 48;  // ⟦每个刚体热槽的字节数|bytes per body hot slot⟧
const OFF_CMD_SLOT_STRIDE: usize = 56;   // ⟦每个命令槽的字节数（v3 中为 64）|bytes per command slot (64 in v3)⟧
const OFF_HANDLE_MAP: usize = 64;        // ⟦u64：索引 -> 句柄映射的偏移|u64: offset of the index -> handle map⟧
const OFF_CMD_RING: usize = 96;          // ⟦u64：命令环的偏移|u64: offset of the command ring⟧
const OFF_CMD_REJECTED: usize = 124;     // ⟦累计被拒绝命令计数器|cumulative rejected-command counter⟧
const OFF_BODY_SLOTS: usize = 152;       // ⟦u64：发布的刚体槽基址|u64: published base of the body slots⟧

// ⟦刚体热槽：pos 8..32、linvel 32..56、angvel 56..80。|Body hot slot: pos 8..32, linvel 32..56, angvel 56..80.⟧
const OFF_SLOT_LINVEL_Y: usize = 40;

// ⟦rigid_body.h: CommandType_AddForce = 0, SetVelocity = 2, ApplyImpulse = 4.|rigid_body.h: CommandType_AddForce = 0, SetVelocity = 2, ApplyImpulse = 4.⟧
const ADD_FORCE: u32 = 0;
const SET_VELOCITY: u32 = 2;
const APPLY_IMPULSE: u32 = 4;
const MPS_CORE_ARENA_FLAG_SEGMENTED: u32 = 1;
const MPS_CMD_PROTOCOL_VERSION: u32 = 3;
const MPS_CMD_HOST_PROTOCOL_SHIFT: u32 = 16;

// ⟦rigid_body.h：cmd_type 位于 0，body_index 位于 4，参数从 8 开始，每个 8 字节。|rigid_body.h: cmd_type at 0, body_index at 4, arguments from 8, 8 bytes each.⟧
const OFF_CMD_TYPE: usize = 0;
const OFF_CMD_BODY: usize = 4;
const OFF_CMD_ARG0: usize = 8;
const CMD_ARG_STRIDE: usize = 8;

unsafe fn hdr_u32(base: *const u8, offset: usize) -> u32 {
    unsafe { (base.add(offset) as *const u32).read_unaligned() }
}

unsafe fn hdr_u64(base: *const u8, offset: usize) -> u64 {
    unsafe { (base.add(offset) as *const u64).read_unaligned() }
}

unsafe fn put_u32(base: *mut u8, offset: usize, value: u32) {
    unsafe { (base.add(offset) as *mut u32).write_unaligned(value) }
}

// ⟦填好一个命令槽，然后通过索引递增发布它。该递增是|Complete one command slot, then publish it with the index bump. The bump is⟧
// ⟦发布操作，因此它之前必须写完全部槽字节。|the release, so every slot byte above must be written before it.⟧
unsafe fn ring_push(base: *mut u8, command_type: u32, body: u32,
                    a0: f64, a1: f64, a2: f64) {
    unsafe {
        let index = hdr_u32(base, OFF_CMD_WRITE);
        let stride = hdr_u32(base, OFF_CMD_SLOT_STRIDE) as usize;
        let slot = base.add(hdr_u64(base, OFF_CMD_RING) as usize + index as usize * stride);

        put_u32(slot, OFF_CMD_TYPE, command_type);
        put_u32(slot, OFF_CMD_BODY, body);
        for (axis, value) in [a0, a1, a2].into_iter().enumerate() {
            (slot.add(OFF_CMD_ARG0 + axis * CMD_ARG_STRIDE) as *mut f64)
                .write_unaligned(value);
        }

        AtomicU32::from_ptr(base.add(OFF_CMD_WRITE) as *mut u32)
            .store(index + 1, Ordering::Release);
    }
}

unsafe fn make_body(world: *mut WorldHandle, x: f64) -> u64 {
    unsafe {
        let builder = rigid_body_builder_create(0);              // ⟦BodyStatus_Dynamic|BodyStatus_Dynamic⟧
        if builder.is_null() {
            panic!("rigid_body_builder_create: {}", last_error_code());
        }
        rigid_body_builder_set_translation(builder, Vec3 { x, y: 0.0, z: 0.0 });
        rigid_body_builder_set_additional_mass(builder, 1.0);    // ⟦1 kg，无碰撞体|1 kg, no collider⟧
        let handle = world_insert_rigid_body(world, rigid_body_builder_build(builder));
        if handle == 0 {
            panic!("world_insert_rigid_body: {}", last_error_code());
        }
        handle
    }
}

fn main() {
    unsafe {
        let world = world_create(Vec3 { x: 0.0, y: 0.0, z: 0.0 });
        if world.is_null() {
            panic!("world_create: {}", last_error_code());
        }
        let handles = [
            make_body(world, 0.0),
            make_body(world, 2.0),
            make_body(world, 4.0),
        ];

        // ⟦每个容量都必须大于零。两个 out 参数是|Every capacity has to be above zero. The two out-parameters are⟧
        // ⟦可选的：描述符是宿主映射时唯一需要的调用。|optional: the descriptor is the one call a host maps with.⟧
        let created = world_create_shared_arena(
            world, 8, 8, 8, 64, std::ptr::null_mut(), std::ptr::null_mut());
        if created.0 == 0 {
            panic!("world_create_shared_arena: {}", last_error_code());
        }

        let mut descriptor = [0_u64; 3];
        if world_shared_arena_descriptor(world, descriptor.as_mut_ptr(), 3) != 3 {
            panic!("descriptor: {}", last_error_code());
        }
        let base = descriptor[0] as *mut u8;
        if hdr_u32(base, OFF_FLAGS) & MPS_CORE_ARENA_FLAG_SEGMENTED != 0 {
            panic!("segmented arena: map the segments instead");
        }

        // ⟦握手，在第一条命令前执行一次。|Handshake, once, before the first command.⟧
        let flags = hdr_u32(base, OFF_FLAGS);
        let host_bits = MPS_CMD_PROTOCOL_VERSION << MPS_CMD_HOST_PROTOCOL_SHIFT;
        put_u32(base, OFF_FLAGS,
                (flags & ((1 << MPS_CMD_HOST_PROTOCOL_SHIFT) - 1)) | host_bits);

        // ⟦一个 60 Hz 命令帧：三条命令、三种命令类型。|One 60 Hz command frame: three commands, three command types.⟧
        ring_push(base, SET_VELOCITY, 0, 0.0, 5.0, 0.0);
        ring_push(base, APPLY_IMPULSE, 1, 0.0, 2.0, 0.0);
        ring_push(base, ADD_FORCE, 2, 0.0, 480.0, 0.0);

        for _ in 0..4 {
            world_step(world, 1.0 / 240.0);        // ⟦四个 240 Hz 步 = 一个 1/60 s 帧|four 240 Hz steps = one 1/60 s frame⟧
        }

        // ⟦arena 索引是位置而非句柄：证明映射仍指向|An arena index is a position, not a handle: prove the map still names⟧
        // ⟦本场景插入的刚体，再信任索引 0、1、2。|the bodies this scene inserted before trusting indices 0, 1 and 2.⟧
        let map = hdr_u64(base, OFF_HANDLE_MAP);
        if map == 0 {
            panic!("no body handle map");
        }
        for (index, &handle) in handles.iter().enumerate() {
            if hdr_u64(base, map as usize + index * 8) != handle {
                panic!("arena index no longer matches insert order");
            }
        }

        let body_slots = hdr_u64(base, OFF_BODY_SLOTS) as usize;
        let body_stride = hdr_u32(base, OFF_BODY_SLOT_STRIDE) as usize;
        let expected = [5.0, 2.0, 2.0];
        let mut from_abi = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
        for (index, &handle) in handles.iter().enumerate() {
            let from_slot = (base.add(body_slots + index * body_stride + OFF_SLOT_LINVEL_Y)
                as *const f64)
                .read_unaligned();

            rigid_body_get_linvel_out(world, handle, &mut from_abi);   // ⟦第二条路径|second path⟧
            if from_slot != from_abi.y {
                panic!("hot slot and rigid_body_get_linvel_out disagree");
            }

            println!("body{index} linvel.y = {from_slot:.6} (expected {:.0})", expected[index]);
            if (from_slot - expected[index]).abs() > 1e-9 {
                panic!("velocity mismatch");
            }
        }

        let rejected = hdr_u32(base, OFF_CMD_REJECTED);
        if rejected != world_get_shared_arena_rejected_commands(world) {
            panic!("rejected counter reads differently through the ABI");
        }
        println!("rejected commands: {rejected}");
        if rejected != 0 {
            panic!("a command was rejected; read last_error_message");
        }

        // ⟦在此之前停止访问 `base`：映射随 arena 一起消失。|Stop touching `base` before this: the mapping dies with the arena.⟧
        world_destroy_shared_arena(world);
        world_destroy(world);
        println!("command ring ok");
    }
}"##;

/// Command ring — the fixed-step host loop and the ten CommandType values.
///
/// The prose is in `i18n/locales/*.ftl` (`cq-*`); the code lives in the
/// constants above so the page can never ship a snippet the site's own i18n
/// pipeline mangles. Every C name is the generated header's, every Java name is
/// the published `MPSNative` surface, and the header offsets are the ones
/// `mps-arena` publishes.
pub fn CommandRingTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-command-ring", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("cq-tag") } }
                h1 { class: "page-title", { t!("cq-title") } }
                p { class: "page-desc", { t!("cq-desc") } }
            }
            div { class: "page-index", "T·55" }
        }

        // ── 1. Two clocks, one ring ─────────────────────────────────────
        div { class: "section-card",
            h2 { class: "section-heading", { t!("cq-s1-title") } }
            p { class: "p-lead", { t!("cq-s1-p1") } }
            p { class: "p-muted", { t!("cq-s1-p2") } }
            p { class: "p-muted", { t!("cq-s1-p3") } }
            p { class: "p-muted", { t!("cq-s1-p4") } }
        }

        // ── 2. The command set ──────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("cq-s2-title") } }
            p { class: "p-lead", { t!("cq-s2-p1") } }

            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("cq-s2-th1") } }
                        th { { t!("cq-s2-th2") } }
                        th { { t!("cq-s2-th3") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("cq-s2-r1c1") } }
                            td { { t!("cq-s2-r1c2") } }
                            td { { t!("cq-s2-r1c3") } }
                        }
                        tr {
                            td { { t!("cq-s2-r2c1") } }
                            td { { t!("cq-s2-r2c2") } }
                            td { { t!("cq-s2-r2c3") } }
                        }
                        tr {
                            td { { t!("cq-s2-r3c1") } }
                            td { { t!("cq-s2-r3c2") } }
                            td { { t!("cq-s2-r3c3") } }
                        }
                        tr {
                            td { { t!("cq-s2-r4c1") } }
                            td { { t!("cq-s2-r4c2") } }
                            td { { t!("cq-s2-r4c3") } }
                        }
                        tr {
                            td { { t!("cq-s2-r5c1") } }
                            td { { t!("cq-s2-r5c2") } }
                            td { { t!("cq-s2-r5c3") } }
                        }
                        tr {
                            td { { t!("cq-s2-r6c1") } }
                            td { { t!("cq-s2-r6c2") } }
                            td { { t!("cq-s2-r6c3") } }
                        }
                        tr {
                            td { { t!("cq-s2-r7c1") } }
                            td { { t!("cq-s2-r7c2") } }
                            td { { t!("cq-s2-r7c3") } }
                        }
                        tr {
                            td { { t!("cq-s2-r8c1") } }
                            td { { t!("cq-s2-r8c2") } }
                            td { { t!("cq-s2-r8c3") } }
                        }
                        tr {
                            td { { t!("cq-s2-r9c1") } }
                            td { { t!("cq-s2-r9c2") } }
                            td { { t!("cq-s2-r9c3") } }
                        }
                        tr {
                            td { { t!("cq-s2-r10c1") } }
                            td { { t!("cq-s2-r10c2") } }
                            td { { t!("cq-s2-r10c3") } }
                        }
                    }
                }
            }

            p { class: "p-muted", { t!("cq-s2-p2") } }
            p { class: "p-muted", { t!("cq-s2-p3") } }
        }

        // ── 3. Writing at 60 Hz ─────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("cq-s3-title") } }
            p { class: "p-lead", { t!("cq-s3-p1") } }

            div { class: "code-block",
                pre { code { { crate::code_loc::loc(CQ_LOOP_C) } } }
            }

            p { class: "p-muted", { t!("cq-s3-p2") } }

            div { class: "callout-note",
                p { { t!("cq-s3-p3") } }
            }

            p { class: "p-muted", { t!("cq-s3-p4") } }
        }

        // ── 4. What a step drains ───────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("cq-s4-title") } }
            p { class: "p-lead", { t!("cq-s4-p1") } }
            ol { class: "ol-plain",
                li { { t!("cq-s4-li1") } }
                li { { t!("cq-s4-li2") } }
                li { { t!("cq-s4-li3") } }
                li { { t!("cq-s4-li4") } }
                li { { t!("cq-s4-li5") } }
                li { { t!("cq-s4-li6") } }
                li { { t!("cq-s4-li7") } }
                li { { t!("cq-s4-li8") } }
            }
            p { class: "p-muted", { t!("cq-s4-p2") } }
        }

        // ── 5. Rejections ───────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("cq-s5-title") } }
            p { class: "p-lead", { t!("cq-s5-p1") } }
            p { class: "p-muted", { t!("cq-s5-p2") } }

            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("cq-s5-th1") } }
                        th { { t!("cq-s5-th2") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("cq-s5-r1c1") } }
                            td { { t!("cq-s5-r1c2") } }
                        }
                        tr {
                            td { { t!("cq-s5-r2c1") } }
                            td { { t!("cq-s5-r2c2") } }
                        }
                        tr {
                            td { { t!("cq-s5-r3c1") } }
                            td { { t!("cq-s5-r3c2") } }
                        }
                        tr {
                            td { { t!("cq-s5-r4c1") } }
                            td { { t!("cq-s5-r4c2") } }
                        }
                        tr {
                            td { { t!("cq-s5-r5c1") } }
                            td { { t!("cq-s5-r5c2") } }
                        }
                        tr {
                            td { { t!("cq-s5-r6c1") } }
                            td { { t!("cq-s5-r6c2") } }
                        }
                        tr {
                            td { { t!("cq-s5-r7c1") } }
                            td { { t!("cq-s5-r7c2") } }
                        }
                    }
                }
            }

            p { class: "p-muted", { t!("cq-s5-p3") } }
        }

        // ── 6. The complete scene ───────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("cq-s6-title") } }
            p { class: "p-lead", { t!("cq-s6-p1") } }

            div { class: "code-lang-group",
                pre { "data-lang": "c", code { { crate::code_loc::loc(CQ_MAIN_C) } } }
                pre { "data-lang": "jni", code { { crate::code_loc::loc(CQ_MAIN_JNI) } } }
                pre { "data-lang": "ffm", code { { crate::code_loc::loc(CQ_MAIN_FFM) } } }
                pre { "data-lang": "rust", code { { crate::code_loc::loc(CQ_MAIN_RUST) } } }
            }

            p { class: "p-muted", { t!("cq-s6-p2") } }

            div { class: "code-block",
                pre { code { { crate::code_loc::loc(CQ_SCENE_OUT) } } }
            }

            p { class: "p-muted", { t!("cq-s6-p3") } }
            p { class: "p-muted", { t!("cq-s6-p4") } }
        }

        }
    }
}
