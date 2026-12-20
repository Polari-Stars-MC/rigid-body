use dioxus::prelude::*;
use dioxus_i18n::t;

// The four C snippets concatenate into one program: setup, budget, burn loop and
// read-back; the last constant is a separate formula-layer Rust block. The code
// lives in module constants because an rsx! string literal is parsed as a format
// string, and the braces in C would start an interpolation.

const MN_SETUP_C: &str = r##"// ⟦一个世界、一颗卫星、一个 arena。本程序只包含 cosmos.h：|One world, one satellite, one arena. This program includes cosmos.h only:⟧
// ⟦两个已发布的头文件都 typedef struct Bool，所以一个翻译单元不能|both published headers typedef struct Bool, so one translation unit cannot⟧
// ⟦同时包含 rigid_body.h 和 cosmos.h。上面的预算程序是它|include rigid_body.h and cosmos.h together. The budget program above is its⟧
// ⟦自己的翻译单元，并打印这里使用的数值。|own translation unit and prints the numbers used here.⟧
#include "cosmos.h"
#include <math.h>
#include <stdio.h>

#define MU    3.986004415e14   // ⟦EARTH_GM，m^3/s^2|EARTH_GM, m^3/s^2⟧
#define R_LEO 7.0e6            // ⟦7 000 km 半径，622 km 高度|7 000 km radius, 622 km altitude⟧
#define R_GEO 4.2164e7         // ⟦42 164 km 半径，35 786 km 高度|42 164 km radius, 35 786 km altitude⟧
#define MASS  5000.0           // ⟦出发时质量，kg|kg at departure⟧
#define DT    1.0              // ⟦s，一次世界步和一次点火步|s, one world step and one burn step⟧
#define DV1   3029.82          // ⟦m/s，由预算程序按这些半径打印|m/s, printed by the budget program for these radii⟧

// ⟦CommandType 4 = ApplyImpulse：a0..a2 为质心处的 N s。|CommandType 4 = ApplyImpulse: a0..a2 are N s at the centre of mass.⟧
// ⟦槽偏移量来自共享 arena 协议 v3，不是本页的选择。|The slot offsets are the shared arena protocol v3, not this page's choice.⟧
static void write_impulse(unsigned char *a, uint32_t body_index,
                          double jx, double jy, double jz) {
    uint64_t ring   = *(uint64_t *)(a + 96);   // ⟦cmd_ring_offset|cmd_ring_offset⟧
    uint32_t stride = *(uint32_t *)(a + 56);   // ⟦cmd_slot_stride|cmd_slot_stride⟧
    uint32_t cap    = *(uint32_t *)(a + 28);   // ⟦max_commands|max_commands⟧
    uint32_t n      = *(uint32_t *)(a + 44);   // ⟦cmd_write = 待处理命令|cmd_write = pending commands⟧
    unsigned char *slot = a + ring + (uint64_t)(n % cap) * stride;
    *(uint32_t *)(slot + 0)  = 4;              // ⟦ApplyImpulse|ApplyImpulse⟧
    *(uint32_t *)(slot + 4)  = body_index;     // ⟦arena 索引，不是句柄|arena index, not the handle⟧
    *(double *)(slot + 8)    = jx;
    *(double *)(slot + 16)   = jy;
    *(double *)(slot + 24)   = jz;
    *(uint32_t *)(a + 44)    = n + 1;          // ⟦提交：下一步会排空它|commit: the next step drains it⟧
}

int main(void) {
    // ⟦dt、求解器迭代次数、ccd 子步、2 = Yoshida4、verlet 子步、软化|dt, solver iterations, ccd substeps, 2 = Yoshida4, verlet substeps, softening⟧
    struct CosmosWorld *world = cosmos_world_create(DT, 8, 0, 2, 1, 0.0);
    if (world == NULL) { printf("world creation failed\n"); return 1; }

    if (!cosmos_world_set_central_body(world, 3)) return 1;     // ⟦地球，仅用于诊断|Earth, diagnostics⟧
    if (cosmos_world_add_celestial(world, 3, 0) < 0) return 1;  // ⟦0 阶 = 点质量|degree 0 = point mass⟧

    double v_leo = sqrt(MU / R_LEO);                            // ⟦7 546.05 m/s|7 546.05 m/s⟧
    uint64_t sat = cosmos_world_insert_body(world,
            cosmos_satellite_builder(MASS, R_LEO, 0.0, 0.0, 0.0, v_leo, 0.0, 10.0));
    if (sat == 0) { printf("insert failed\n"); return 1; }

    uint64_t base = 0, size = 0;
    if (cosmos_world_create_shared_arena(world, 4, 64, &base, &size) != 1) return 1;
    unsigned char *a = (unsigned char *)base;

    // ⟦必须握手：flags 第 16..32 位必须声明命令协议 3。|Mandatory handshake: flags bits 16..32 must declare command protocol 3.⟧
    uint32_t flags = *(uint32_t *)(a + 12);
    *(uint32_t *)(a + 12) = (flags & 0xFFFFu) | (3u << 16);
"##;

const MN_SETUP_JNI: &str = r##"// ⟦ManeuverSetupJni.java —— 通过 JNI 接口完成同样的轨道设置。|ManeuverSetupJni.java -- the same orbit setup through the JNI surface.⟧
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class ManeuverSetupJni {
    public static void main(String[] args) {
        System.load(args[0]);                       // ⟦libmps / mps.dll / libmps.dylib|libmps / mps.dll / libmps.dylib⟧

        final double MU = 3.986004415e14;           // ⟦EARTH_GM，m^3/s^2|EARTH_GM, m^3/s^2⟧
        final double R_LEO = 7.0e6;                 // ⟦7 000 km 半径，622 km 高度|7 000 km radius, 622 km altitude⟧
        final double MASS = 5000.0;                 // ⟦出发时质量，kg|kg at departure⟧
        final double DT = 1.0;                      // ⟦s，一次世界步和一次点火步|s, one world step and one burn step⟧

        // ⟦dt、求解器迭代次数、ccd 子步、2 = Yoshida4、verlet 子步、软化|dt, solver iterations, ccd substeps, 2 = Yoshida4, verlet substeps, softening⟧
        long world = cosmosWorldCreate(DT, 8, 0, 2, 1, 0.0);
        if (world == -1L) throw new IllegalStateException("world creation failed");

        if (!cosmosWorldSetCentralBody(world, 3)) throw new IllegalStateException("central body");
        if (cosmosWorldAddCelestial(world, 3, 0) < 0) throw new IllegalStateException("celestial");

        double vLeo = Math.sqrt(MU / R_LEO);        // ⟦7 546.05 m/s|7 546.05 m/s⟧
        long sat = cosmosWorldInsertBody(world,
                cosmosSatelliteBuilder(MASS, R_LEO, 0.0, 0.0, 0.0, vLeo, 0.0, 10.0));
        if (sat == -1L) throw new IllegalStateException("insert failed");

        try (Arena arena = Arena.ofConfined()) {
            MemorySegment base = arena.allocate(8);  // ⟦uint64_t out_address|uint64_t out_address⟧
            MemorySegment size = arena.allocate(8);  // ⟦uint64_t out_size|uint64_t out_size⟧
            if (!cosmosWorldCreateSharedArena(world, 4, 64, base.address(), size.address())) {
                throw new IllegalStateException("arena: " + abiLastErrorCode());
            }
            // ⟦arena 是宿主内存：映射一次并保留该 segment。|The arena is host memory: map it once and keep the segment.⟧
            MemorySegment a = MemorySegment.ofAddress(base.get(ValueLayout.JAVA_LONG, 0))
                    .reinterpret(size.get(ValueLayout.JAVA_LONG, 0));

            // ⟦必须握手：flags 第 16..32 位必须声明命令协议 3。|Mandatory handshake: flags bits 16..32 must declare command protocol 3.⟧
            int flags = a.get(ValueLayout.JAVA_INT, 12L);
            a.set(ValueLayout.JAVA_INT, 12L, (flags & 0xFFFF) | (3 << 16));

            System.out.printf("probe at %.3f km, arena %d bytes%n",
                    R_LEO / 1e3, size.get(ValueLayout.JAVA_LONG, 0));
        }
        cosmosWorldDestroy(world);
    }

    // ⟦CommandType 4 = ApplyImpulse：a0..a2 为质心处的 N s。|CommandType 4 = ApplyImpulse: a0..a2 are N s at the centre of mass.⟧
    private static void writeImpulse(MemorySegment a, int bodyIndex,
                                     double jx, double jy, double jz) {
        long ring = a.get(ValueLayout.JAVA_LONG, 96L);      // ⟦cmd_ring_offset|cmd_ring_offset⟧
        int stride = a.get(ValueLayout.JAVA_INT, 56L);      // ⟦cmd_slot_stride|cmd_slot_stride⟧
        int cap = a.get(ValueLayout.JAVA_INT, 28L);         // ⟦max_commands|max_commands⟧
        int n = a.get(ValueLayout.JAVA_INT, 44L);           // ⟦cmd_write = 待处理命令|cmd_write = pending commands⟧
        long slot = ring + (long) (n % cap) * stride;
        a.set(ValueLayout.JAVA_INT, slot, 4);               // ⟦ApplyImpulse|ApplyImpulse⟧
        a.set(ValueLayout.JAVA_INT, slot + 4L, bodyIndex);  // ⟦arena 索引，不是句柄|arena index, not the handle⟧
        a.set(ValueLayout.JAVA_DOUBLE, slot + 8L, jx);
        a.set(ValueLayout.JAVA_DOUBLE, slot + 16L, jy);
        a.set(ValueLayout.JAVA_DOUBLE, slot + 24L, jz);
        a.set(ValueLayout.JAVA_INT, 44L, n + 1);            // ⟦提交：下一步会排空它|commit: the next step drains it⟧
    }
}"##;

const MN_SETUP_FFM: &str = r##"// ⟦ManeuverSetupFfm.java —— 同样的轨道设置，将 C 入口作为 downcall。|ManeuverSetupFfm.java -- the same orbit setup with the C entries as downcalls.⟧
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.MemoryLayout;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.SymbolLookup;
import java.lang.invoke.MethodHandle;

import static java.lang.foreign.ValueLayout.*;

public final class ManeuverSetupFfm {
    // ⟦struct Bool 占一个字节，所以探测返回一个组，而不是标量。|struct Bool is one byte, so the probe returns a group, not a scalar.⟧
    private static final MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);
    private static final Linker LINKER = Linker.nativeLinker();

    private static MethodHandle fn(SymbolLookup lib, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(), fd);
    }

    public static void main(String[] args) throws Throwable {
        System.load(args[0]);                       // ⟦mps-jni 的 cdylib|the mps-jni cdylib⟧
        SymbolLookup lib = SymbolLookup.loaderLookup();

        final double MU = 3.986004415e14;           // ⟦EARTH_GM，m^3/s^2|EARTH_GM, m^3/s^2⟧
        final double R_LEO = 7.0e6;                 // ⟦7 000 km 半径|7 000 km radius⟧
        final double MASS = 5000.0;                 // ⟦出发时质量，kg|kg at departure⟧
        final double DT = 1.0;                      // ⟦s，一次世界步|s, one world step⟧

        try (Arena arena = Arena.ofConfined()) {
            MethodHandle supportsFfm = fn(lib, "abi_supports_ffm", FunctionDescriptor.of(BOOL));
            if (((MemorySegment) supportsFfm.invokeExact((SegmentAllocator) arena)).get(JAVA_BYTE, 0L) == 0) {
                throw new IllegalStateException("not an FFM-capable build");
            }

            MethodHandle worldCreate = fn(lib, "cosmos_world_create", FunctionDescriptor.of(
                    ADDRESS, C_DOUBLE, JAVA_INT, JAVA_INT, JAVA_INT, JAVA_INT, C_DOUBLE));
            MethodHandle setCentral = fn(lib, "cosmos_world_set_central_body",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT));
            MethodHandle addCelestial = fn(lib, "cosmos_world_add_celestial",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, JAVA_INT));
            MethodHandle satellite = fn(lib, "cosmos_satellite_builder", FunctionDescriptor.of(
                    ADDRESS, C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE,
                    C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE));
            MethodHandle insert = fn(lib, "cosmos_world_insert_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle createArena = fn(lib, "cosmos_world_create_shared_arena",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, JAVA_INT, ADDRESS, ADDRESS));
            MethodHandle worldDestroy = fn(lib, "cosmos_world_destroy",
                    FunctionDescriptor.ofVoid(ADDRESS));

            MemorySegment world = (MemorySegment) worldCreate.invokeExact(DT, 8, 0, 2, 1, 0.0);
            if (world.address() == 0L) throw new IllegalStateException("world creation failed");
            if ((byte) setCentral.invokeExact(world, 3) == 0) throw new IllegalStateException("central body");
            if ((int) addCelestial.invokeExact(world, 3, 0) < 0) throw new IllegalStateException("celestial");

            double vLeo = Math.sqrt(MU / R_LEO);    // ⟦7 546.05 m/s|7 546.05 m/s⟧
            long sat = (long) insert.invokeExact(world, (MemorySegment) satellite.invokeExact(
                    MASS, R_LEO, 0.0, 0.0, 0.0, vLeo, 0.0, 10.0));
            if (sat == 0L) throw new IllegalStateException("insert failed");

            MemorySegment base = arena.allocate(JAVA_LONG), bytes = arena.allocate(JAVA_LONG);
            if ((int) createArena.invokeExact(world, 4, 64, base, bytes) != 1) {
                throw new IllegalStateException("arena create failed");
            }
            MemorySegment a = MemorySegment.ofAddress(base.get(JAVA_LONG, 0L))
                    .reinterpret(bytes.get(JAVA_LONG, 0L));

            // ⟦必须握手：flags 第 16..32 位必须声明命令协议 3。|Mandatory handshake: flags bits 16..32 must declare command protocol 3.⟧
            a.set(JAVA_INT, 12L, (a.get(JAVA_INT, 12L) & 0xFFFF) | (3 << 16));
            System.out.printf("probe at %.3f km, arena %d bytes%n", R_LEO / 1e3, a.byteSize());

            worldDestroy.invokeExact(world);
        }
    }

    // ⟦CommandType 4 = ApplyImpulse：a0..a2 为质心处的 N s。|CommandType 4 = ApplyImpulse: a0..a2 are N s at the centre of mass.⟧
    private static void writeImpulse(MemorySegment a, int bodyIndex,
                                     double jx, double jy, double jz) {
        long ring = a.get(JAVA_LONG, 96L);                  // ⟦cmd_ring_offset|cmd_ring_offset⟧
        int stride = a.get(JAVA_INT, 56L);                  // ⟦cmd_slot_stride|cmd_slot_stride⟧
        int cap = a.get(JAVA_INT, 28L);                     // ⟦max_commands|max_commands⟧
        int n = a.get(JAVA_INT, 44L);                       // ⟦cmd_write = 待处理命令|cmd_write = pending commands⟧
        long slot = ring + (long) (n % cap) * stride;
        a.set(JAVA_INT, slot, 4);                           // ⟦ApplyImpulse|ApplyImpulse⟧
        a.set(JAVA_INT, slot + 4L, bodyIndex);              // ⟦arena 索引，不是句柄|arena index, not the handle⟧
        a.set(C_DOUBLE, slot + 8L, jx);
        a.set(C_DOUBLE, slot + 16L, jy);
        a.set(C_DOUBLE, slot + 24L, jz);
        a.set(JAVA_INT, 44L, n + 1);                        // ⟦提交：下一步会排空它|commit: the next step drains it⟧
    }
}"##;

// The same orbit setup from a Rust host: cosmos.h is the only contract, so the
// opaque handles, the by-value Vec3 and every entry are declared here.
const MN_SETUP_RUST: &str = r##"// ⟦maneuver_setup.rs —— 从 Rust 宿主通过 C ABI 完成同样的轨道设置。|maneuver_setup.rs -- the same orbit setup through the C ABI from a Rust host.⟧

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Vec3 {
    x: f64,
    y: f64,
    z: f64,
}

// ⟦头文件中的 struct Bool 占一个字节；本程序不传它，但|struct Bool is one byte in the header; this program passes none, but the⟧
// ⟦布局仍然声明，以保持镜像完整。|layout is declared so the mirror stays complete.⟧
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
    fn cosmos_world_set_central_body(world: *mut CosmosWorld, id: i32) -> u8;
    fn cosmos_world_add_celestial(
        world: *mut CosmosWorld,
        celestial_id: i32,
        max_sh_degree: u32,
    ) -> i32;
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
    fn cosmos_world_create_shared_arena(
        world: *mut CosmosWorld,
        max_bodies: u32,
        max_commands: u32,
        out_address: *mut u64,
        out_size: *mut u64,
    ) -> i32;
    fn cosmos_world_get_shared_arena_rejected_commands(world: *const CosmosWorld) -> u32;
    fn cosmos_world_step(world: *mut CosmosWorld, dt: f64) -> i32;
    fn cosmos_body_linvel_out(world: *const CosmosWorld, body: u64, out: *mut Vec3) -> i32;
}

const MU: f64 = 3.986004415e14; // ⟦EARTH_GM，m^3/s^2|EARTH_GM, m^3/s^2⟧
const R_LEO: f64 = 7.0e6; // ⟦7 000 km 半径，622 km 高度|7 000 km radius, 622 km altitude⟧
const MASS: f64 = 5000.0; // ⟦出发时质量，kg|kg at departure⟧
const DT: f64 = 1.0; // ⟦s，一次世界步和一次点火步|s, one world step and one burn step⟧
const DV1: f64 = 3029.82; // ⟦m/s，由预算程序按这些半径打印|m/s, printed by the budget program for these radii⟧

// ⟦CommandType 4 = ApplyImpulse：a0..a2 为质心处的 N s。|CommandType 4 = ApplyImpulse: a0..a2 are N s at the centre of mass.⟧
// ⟦槽偏移量来自共享 arena 协议 v3，不是本页的选择。|The slot offsets are the shared arena protocol v3, not this page's choice.⟧
unsafe fn write_impulse(a: *mut u8, body_index: u32, jx: f64, jy: f64, jz: f64) {
    unsafe {
        let ring = (a.add(96) as *const u64).read_unaligned(); // ⟦cmd_ring_offset|cmd_ring_offset⟧
        let stride = (a.add(56) as *const u32).read_unaligned(); // ⟦cmd_slot_stride|cmd_slot_stride⟧
        let cap = (a.add(28) as *const u32).read_unaligned(); // ⟦max_commands|max_commands⟧
        let n = (a.add(44) as *const u32).read_unaligned(); // ⟦cmd_write = 待处理命令|cmd_write = pending commands⟧
        let slot = a.add(ring as usize + (n % cap) as usize * stride as usize);
        (slot as *mut u32).write_unaligned(4); // ⟦ApplyImpulse|ApplyImpulse⟧
        (slot.add(4) as *mut u32).write_unaligned(body_index); // ⟦arena 索引，不是句柄|arena index, not the handle⟧
        (slot.add(8) as *mut f64).write_unaligned(jx);
        (slot.add(16) as *mut f64).write_unaligned(jy);
        (slot.add(24) as *mut f64).write_unaligned(jz);
        (a.add(44) as *mut u32).write_unaligned(n + 1); // ⟦提交：下一步会排空它|commit: the next step drains it⟧
    }
}

fn main() {
    unsafe {
        // ⟦dt、求解器迭代次数、ccd 子步、2 = Yoshida4、verlet 子步、软化|dt, solver iterations, ccd substeps, 2 = Yoshida4, verlet substeps, softening⟧
        let world = cosmos_world_create(DT, 8, 0, 2, 1, 0.0);
        assert!(!world.is_null(), "world creation failed");

        // ⟦地球，仅用于诊断；0 阶 = 点质量。|Earth, diagnostics only; degree 0 = point mass.⟧
        assert_ne!(cosmos_world_set_central_body(world, 3), 0, "central body");
        assert!(cosmos_world_add_celestial(world, 3, 0) >= 0, "celestial");

        let v_leo = (MU / R_LEO).sqrt(); // ⟦7 546.05 m/s|7 546.05 m/s⟧
        let sat = cosmos_world_insert_body(
            world,
            cosmos_satellite_builder(MASS, R_LEO, 0.0, 0.0, 0.0, v_leo, 0.0, 10.0),
        );
        assert_ne!(sat, 0, "insert failed");

        let mut base: u64 = 0;
        let mut size: u64 = 0;
        assert_eq!(
            cosmos_world_create_shared_arena(world, 4, 64, &mut base, &mut size),
            1,
            "arena"
        );
        let a = base as *mut u8;

        // ⟦必须握手：flags 第 16..32 位必须声明命令协议 3。|Mandatory handshake: flags bits 16..32 must declare command protocol 3.⟧
        let flags = (a.add(12) as *const u32).read_unaligned();
        (a.add(12) as *mut u32).write_unaligned((flags & 0xFFFF) | (3 << 16));

        // ⟦出发冲量：沿当前速度方向施加 mass * DV1，然后|The departure impulse: mass * DV1 along the current velocity, then the⟧
        // ⟦用一步排空命令环。|one step that drains the command ring.⟧
        let mut v = Vec3::default();
        assert_eq!(cosmos_body_linvel_out(world, sat, &mut v), 1, "velocity");
        let speed = (v.x * v.x + v.y * v.y + v.z * v.z).sqrt();
        write_impulse(
            a,
            0,
            MASS * DV1 * v.x / speed,
            MASS * DV1 * v.y / speed,
            MASS * DV1 * v.z / speed,
        );
        assert!(cosmos_world_step(world, DT) >= 0, "step");
        assert_eq!(
            cosmos_world_get_shared_arena_rejected_commands(world),
            0,
            "the departure command was rejected"
        );

        println!("probe at {:.3} km, arena {size} bytes", R_LEO / 1e3);

        cosmos_world_destroy(world);
    }
}"##;

const MN_BUDGET_C: &str = r##"// ⟦budget.c —— 自己的翻译单元，仅包含 rigid_body.h：公式出口|budget.c -- its own translation unit, rigid_body.h only: the formula exits⟧
// ⟦在那里，而这个头文件不能与 cosmos.h 混用。|live there, and this header cannot be mixed with cosmos.h.⟧
#include "rigid_body.h"
#include <math.h>
#include <stdio.h>

#define MU    3.986004415e14   // ⟦EARTH_GM，m^3/s^2|EARTH_GM, m^3/s^2⟧
#define R_LEO 7.0e6
#define R_GEO 4.2164e7

int main(void) {
    struct HohmannTransfer plan;
    if (!space_hohmann_transfer(MU, R_LEO, R_GEO, &plan)._0) return 1;

    printf("v_leo %.2f  v_geo %.2f m/s\n", sqrt(MU / R_LEO), sqrt(MU / R_GEO));
    printf("dv1 %.2f  dv2 %.2f  total %.2f m/s  tof %.2f s\n",
           plan.delta_v1, plan.delta_v2, plan.total_delta_v, plan.transfer_time);
    printf("mass ratio %.4f at 320 s Isp\n",
           exp(plan.total_delta_v / (320.0 * 9.80665)));
    return 0;
}"##;

const MN_BURN_C: &str = r##"    // ⟦---- 出发：沿当前速度方向施加 mass * DV1 ----------------|---- departure: mass * DV1 along the current velocity ----------------⟧
    struct Vec3 v0 = { 0.0, v_leo, 0.0 }, departure;
    if (cosmos_hohmann_departure_velocity(MU, R_LEO, R_GEO, v0, &departure) != 0) return 1;
    printf("departure %.2f m/s along the velocity\n", departure.y);

    struct Vec3 p, v;
    cosmos_body_linvel_out(world, sat, &v);
    double speed = sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
    write_impulse(a, 0, MASS * DV1 * v.x / speed,
                       MASS * DV1 * v.y / speed,
                       MASS * DV1 * v.z / speed);
    if (cosmos_world_step(world, DT) < 0) return 1;
    if (cosmos_world_get_shared_arena_rejected_commands(world) != 0) return 1;

    // ⟦---- 滑行到远地点：r dot v 在那里变号 -----------------|---- coast to apoapsis: r dot v changes sign there -----------------⟧
    int climbed = 0, steps = 0;
    for (; steps < 20000; steps++) {
        if (cosmos_world_step(world, DT) < 0) return 1;
        cosmos_body_translation_out(world, sat, &p);
        cosmos_body_linvel_out(world, sat, &v);
        double rdot = p.x * v.x + p.y * v.y + p.z * v.z;
        if (rdot > 0.0) climbed = 1;
        if (climbed && rdot <= 0.0) break;
    }

    // ⟦---- 在实际达到的半径上圆化 --------------------|---- circularise at the radius actually reached --------------------⟧
    cosmos_body_translation_out(world, sat, &p);
    cosmos_body_linvel_out(world, sat, &v);
    double r = sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
    speed = sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
    double dv2 = sqrt(MU / r) - speed;
    write_impulse(a, 0, MASS * dv2 * v.x / speed,
                       MASS * dv2 * v.y / speed,
                       MASS * dv2 * v.z / speed);
    if (cosmos_world_step(world, DT) < 0) return 1;

    printf("apoapsis after %d steps: r %.3f km, dv2 %.2f m/s\n",
           steps, r / 1e3, dv2);
"##;

const MN_READ_C: &str = r##"    // ⟦---- 读回轨道 -------------------------------------------|---- read the orbit back -------------------------------------------⟧
    struct Vec3 pos, vel;
    if (cosmos_body_translation_out(world, sat, &pos) != 1) return 1;
    if (cosmos_body_linvel_out(world, sat, &vel) != 1) return 1;

    // ⟦不用公式头文件求轨道要素：vis-viva 给出 a，偏心率|Elements without the formula header: vis-viva gives a, the eccentricity⟧
    // ⟦向量给出 e，cosmos_mean_motion 给出 n。|vector gives e, and cosmos_mean_motion gives n.⟧
    double r2 = pos.x * pos.x + pos.y * pos.y + pos.z * pos.z;
    double v2 = vel.x * vel.x + vel.y * vel.y + vel.z * vel.z;
    double r  = sqrt(r2);
    double a  = 1.0 / (2.0 / r - v2 / MU);
    double rv = pos.x * vel.x + pos.y * vel.y + pos.z * vel.z;
    double ex = ((v2 - MU / r) * pos.x - rv * vel.x) / MU;
    double ey = ((v2 - MU / r) * pos.y - rv * vel.y) / MU;
    double ez = ((v2 - MU / r) * pos.z - rv * vel.z) / MU;
    double e  = sqrt(ex * ex + ey * ey + ez * ez);

    double n = 0.0;
    if (cosmos_mean_motion(MU, a, &n) != 0) return 1;
    printf("a %.1f m  e %.3e  period %.2f s\n", a, e, 6.283185307179586 / n);

    // ⟦批量形式：每个动态刚体 7 个 f64，位置 + 四元数 i j k w。|The batch form: 7 f64 per dynamic body, position + quaternion i j k w.⟧
    uint64_t handles[4];
    double values[4 * 7];
    uint32_t written = cosmos_world_dynamic_body_snapshot(world, handles, values, 4);
    printf("%u bodies: first at %.3e %.3e %.3e m\n",
           written, values[0], values[1], values[2]);

    cosmos_world_destroy(world);
    return 0;
}
"##;

const MN_VARIANTS_RUST: &str = r##"use mps_formula::celestial_data::EARTH_GM;
use mps_formula::ffi::Vec3;
use mps_formula::spaceflight::{
    combined_maneuver_delta_v, lambert_universal_variable, plane_change_delta_v,
};

let r_leo = 7.0e6;
let r_geo = 4.2164e7;
let v_geo = (EARTH_GM / r_geo).sqrt();
let di = 28.5_f64.to_radians();

// ⟦GEO 上的同样 28.5 deg：2 v sin(di / 2) = 1 513.68 m/s。|The same 28.5 deg at GEO: 2 v sin(di / 2) = 1 513.68 m/s.⟧
let plane = plane_change_delta_v(v_geo, di).expect("positive speed and angle");

// ⟦并入远地点圆化：1 810.75 m/s，而不是 1 433.93 + 1 513.68。|Folded into the apogee circularisation: 1 810.75 m/s, not 1 433.93 + 1 513.68.⟧
let (_, combined, total) =
    combined_maneuver_delta_v(EARTH_GM, r_leo, r_geo, di).expect("valid radii");

// ⟦Lambert 四分之一圆：单位半径、单位 mu、dt = pi / 2。求解器自己的|Lambert quarter circle: unit radius, unit mu, dt = pi / 2. The solver's own⟧
// ⟦测试用例返回两端处的单位圆轨道速度。|test case returns the unit circular velocity at each end.⟧
let (v1, v2) = lambert_universal_variable(
    Vec3 { x: 1.0, y: 0.0, z: 0.0 },
    Vec3 { x: 0.0, y: 1.0, z: 0.0 },
    std::f64::consts::FRAC_PI_2,
    1.0,
    true,
).expect("the circular arc converges");

println!("plane {plane:.2} m/s, combined {combined:.2} (total {total:.2})");
println!("Lambert departure ({:.0}, {:.0}, {:.0}), arrival ({:.0}, {:.0}, {:.0})",
         v1.x, v1.y, v1.z, v2.x, v2.y, v2.z);
"##;

/// Orbital maneuvers - a complete LEO-to-GEO walkthrough on `mps-cosmos`.
///
/// Prose lives in `i18n/locales/*.ftl`; the code lives in the constants above so
/// a snippet can never be mangled by the i18n pipeline.
pub fn ManeuverTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-maneuver", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("mn-tag") } }
                h1 { class: "page-title", { t!("mn-title") } }
                p { class: "page-desc", { t!("mn-desc") } }
            }
            div { class: "page-index", "T·28" }
        }

            // ── Page intro ─────────────────────────────────────────────
            div { class: "section-card",
                p { class: "p-lead", { t!("mn-intro") } }
            }

            // ── 1. Orbit setup ─────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("mn-s1-title") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(MN_SETUP_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(MN_SETUP_JNI) } } }
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(MN_SETUP_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(MN_SETUP_RUST) } } }
                }
                p { class: "p-muted", { t!("mn-s1-p2") } }
                p { class: "p-muted", { t!("mn-s1-p3") } }
            }

            // ── 2. Analytic budget ─────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("mn-s2-title") } }
                p { class: "p-lead", { t!("mn-s2-p1") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(MN_BUDGET_C) } } }
                }
                p { class: "p-muted", { t!("mn-s2-p2") } }
                p { class: "p-muted", { t!("mn-s2-p3") } }
                p { class: "p-muted", { t!("mn-s2-p4") } }
            }

            // ── 3. Burn loop ───────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("mn-s3-title") } }
                p { class: "p-lead", { t!("mn-s3-p1") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(MN_BURN_C) } } }
                }
                p { class: "p-muted", { t!("mn-s3-p2") } }
                p { class: "p-muted", { t!("mn-s3-p3") } }
                div { class: "callout-note",
                    p { { t!("mn-s3-note") } }
                }
            }

            // ── 4. Read-back ───────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("mn-s4-title") } }
                p { class: "p-lead", { t!("mn-s4-p1") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(MN_READ_C) } } }
                }
                p { class: "p-muted", { t!("mn-s4-p2") } }
                p { class: "p-muted", { t!("mn-s4-p3") } }
            }

            // ── 5. Variants ────────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("mn-s5-title") } }
                p { class: "p-lead", { t!("mn-s5-p1") } }
                p { class: "p-muted", { t!("mn-s5-p2") } }
                p { class: "p-muted", { t!("mn-s5-p3") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(MN_VARIANTS_RUST) } } }
                }
                p { class: "p-muted", { t!("mn-s5-p4") } }
            }

            // ── 6. Pitfalls ────────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("mn-s6-title") } }
                ul { class: "ul-plain",
                    li { { t!("mn-s6-li-1") } }
                    li { { t!("mn-s6-li-2") } }
                    li { { t!("mn-s6-li-3") } }
                    li { { t!("mn-s6-li-4") } }
                    li { { t!("mn-s6-li-5") } }
                    li { { t!("mn-s6-li-6") } }
                    li { { t!("mn-s6-li-7") } }
                }
            }

        }
    }
}
