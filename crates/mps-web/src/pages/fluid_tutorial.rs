use dioxus::prelude::*;
use dioxus_i18n::t;

// The snippets stay in module-level constants: a literal inside `rsx!` is parsed
// as a format string, so a brace in Java would start an interpolation. Every
// symbol below is a published entry of the C header and of the JNI surface.

const FL_S1_C1: &str = r##"long world = worldCreate(0, -9.81, 0);

// ⟦h = 0.25 m, k = 2000, rho0 = 1000, mu = 0.01, sigma = 0.02|h = 0.25 m, k = 2000, rho0 = 1000, mu = 0.01, sigma = 0.02⟧
int fluid = fluidCreate(world, 0, -9.81, 0, 0.25, 2000.0, 1000.0, 0.01, 0.02);
if (fluid < 0) throw new IllegalStateException("fluidCreate: " + abiLastErrorCode());

// ⟦在第一步之前填充粒子云；每次调用返回粒子索引或 -1|Fill the cloud before the first step; every call returns the particle index or -1⟧
for (int x = 0; x < 32; x++)
    for (int y = 0; y < 32; y++)
        for (int z = 0; z < 8; z++)
            if (fluidAddParticle(world, fluid, x * 0.2, 2.0 + z * 0.2, y * 0.2,
                    0, 0, 0, 1.0e-3) < 0)
                throw new IllegalStateException("particle: " + abiLastErrorCode());

// ⟦管线在每一步都会重新读取这些值，因此它们可以在运行期间改变|The pipeline re-reads these on every step, so they can change while it runs⟧
fluidSetPipelineLimits(world, fluid,
        1 << 20 /* ⟦粒子上限，0 = 无上限|particle cap, 0 = no cap⟧ */,
        256 /* ⟦每个轴的单元数|cells per axis⟧ */, 1 << 20 /* ⟦cells|cells⟧ */, 1 << 22 /* ⟦pairs|pairs⟧ */);
fluidSetStackMode(world, fluid, 1);              // ⟦1 = 每个单元一个栈|1 = one stack per cell⟧
fluidSetStepOptions(world, fluid, 1, 1, 1, 0);   // ⟦stack / SIMD / parallel / 保留扫描|stack / SIMD / parallel / keep the sweep⟧"##;

const FL_S1_FFM: &str = r##"// ⟦通过 java.lang.foreign 的同一个池。这里的 u32 句柄是 int，并且|The same pool through java.lang.foreign. The u32 handles are ints here and⟧
// ⟦拒绝值是 0xFFFFFFFF，读作 -1。|the refusal is 0xFFFFFFFF, which reads as -1.⟧
import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

public final class FluidPoolFfm {
    static final MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);
    static final MemoryLayout VEC3 = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);

    public static void main(String[] args) throws Throwable {
        Linker linker = Linker.nativeLinker();
        try (Arena arena = Arena.ofConfined()) {
            // ⟦结构体返回值会让句柄先接收一个 SegmentAllocator；|A struct return makes the handle take a SegmentAllocator first;⟧
            // ⟦invokeExact 匹配静态类型，因此要按该类型绑定。|invokeExact matches the static type, so bind it as that type.⟧
            SegmentAllocator alloc = arena;
            SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(args[0]), arena);  // ⟦mps_ffm|mps_ffm⟧
            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(args[1]), arena);    // ⟦libmps|libmps⟧

            MethodHandle supportsFfm = linker.downcallHandle(
                    probe.find("abi_supports_ffm").orElseThrow(), FunctionDescriptor.of(BOOL));
            if (((MemorySegment) supportsFfm.invokeExact(alloc)).get(JAVA_BYTE, 0L) == 0) {
                throw new IllegalStateException("probe: no FFM surface");
            }

            MethodHandle worldCreate = linker.downcallHandle(lib.find("world_create").orElseThrow(),
                    FunctionDescriptor.of(ADDRESS, VEC3));
            MethodHandle fluidCreate = linker.downcallHandle(lib.find("fluid_create").orElseThrow(),
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, C_DOUBLE, C_DOUBLE, C_DOUBLE,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE));
            MethodHandle addParticle = linker.downcallHandle(
                    lib.find("fluid_add_particle").orElseThrow(),
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, C_DOUBLE, C_DOUBLE,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE));
            MethodHandle setLimits = linker.downcallHandle(
                    lib.find("fluid_set_pipeline_limits").orElseThrow(),
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_INT, JAVA_INT,
                            JAVA_INT, JAVA_INT));
            MethodHandle setStackMode = linker.downcallHandle(
                    lib.find("fluid_set_stack_mode").orElseThrow(),
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_INT));
            MethodHandle setStepOptions = linker.downcallHandle(
                    lib.find("fluid_set_step_options").orElseThrow(),
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_INT, BOOL, BOOL, BOOL));
            MethodHandle particleCount = linker.downcallHandle(
                    lib.find("fluid_particle_count").orElseThrow(),
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT));
            MethodHandle worldDestroy = linker.downcallHandle(
                    lib.find("world_destroy").orElseThrow(), FunctionDescriptor.ofVoid(ADDRESS));

            MemorySegment world = (MemorySegment) worldCreate.invokeExact(vec(arena, 0.0, -9.81, 0.0));

            // ⟦h = 0.25 m, k = 2000, rho0 = 1000, mu = 0.01, sigma = 0.02.|h = 0.25 m, k = 2000, rho0 = 1000, mu = 0.01, sigma = 0.02.⟧
            int fluid = (int) fluidCreate.invokeExact(world, 0.0, -9.81, 0.0,
                    0.25, 2000.0, 1000.0, 0.01, 0.02);
            if (fluid == -1) throw new IllegalStateException("fluid_create refused");

            // ⟦在第一步之前填充粒子云；每次调用返回索引或 -1。|Fill the cloud before the first step; every call returns the index or -1.⟧
            for (int x = 0; x < 32; x++) {
                for (int y = 0; y < 32; y++) {
                    for (int z = 0; z < 8; z++) {
                        int index = (int) addParticle.invokeExact(world, fluid,
                                x * 0.2, 2.0 + z * 0.2, y * 0.2,
                                0.0, 0.0, 0.0, 1.0e-3);
                        if (index == -1) throw new IllegalStateException("particle refused");
                    }
                }
            }

            // ⟦管线在每一步都会重新读取这些值，因此它们可以在运行期间改变。|The pipeline re-reads these on every step, so they can change while it runs.⟧
            requireTrue((MemorySegment) setLimits.invokeExact(alloc, world, fluid,
                    1 << 20 /* ⟦粒子上限，0 = 无上限|particle cap, 0 = no cap⟧ */,
                    256 /* ⟦每个轴的单元数|cells per axis⟧ */, 1 << 20 /* ⟦cells|cells⟧ */, 1 << 22 /* ⟦pairs|pairs⟧ */),
                    "limits");
            requireTrue((MemorySegment) setStackMode.invokeExact(alloc, world, fluid, 1),
                    "stack mode");                          // ⟦1 = 每个单元一个栈|1 = one stack per cell⟧
            requireTrue((MemorySegment) setStepOptions.invokeExact(alloc, world, fluid,
                    1, bool(arena, true), bool(arena, true), bool(arena, false)),
                    "step options");                        // ⟦stack / SIMD / parallel / 不扫描|stack / SIMD / parallel / no sweep⟧

            System.out.printf("pool ready: %d particles%n",
                    (int) particleCount.invokeExact(world, fluid));
            worldDestroy.invokeExact(world);
        }
    }

    static void requireTrue(MemorySegment bool, String what) {
        if (bool.get(JAVA_BYTE, 0L) == 0) throw new IllegalStateException(what);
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

const FL_S1_C1_C: &str = r##"/* ⟦通过 C ABI 的同一个池：rigid_body.h 声明了每个入口。|The same pool through the C ABI: rigid_body.h declares every entry.⟧
   ⟦构建：cc fluid.c -I crates/mps-core/include -L target/release -lmps|build: cc fluid.c -I crates/mps-core/include -L target/release -lmps⟧ */
#include <stdint.h>
#include <stdio.h>

#include "rigid_body.h"

int main(void) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    if (world == NULL) {
        fprintf(stderr, "world: %s\n", last_error_message());
        return 1;
    }

    /* ⟦h = 0.25 m, k = 2000, rho0 = 1000, mu = 0.01, sigma = 0.02.|h = 0.25 m, k = 2000, rho0 = 1000, mu = 0.01, sigma = 0.02.⟧ */
    uint32_t fluid = fluid_create(world, 0.0, -9.81, 0.0,
                                  0.25, 2000.0, 1000.0, 0.01, 0.02);
    if (fluid == UINT32_MAX) {
        fprintf(stderr, "fluid_create: %s\n", last_error_message());
        world_destroy(world);
        return 1;
    }

    /* ⟦在第一步之前填充粒子云；被拒绝的插入返回 UINT32_MAX。|Fill the cloud before the first step; a refused insert is UINT32_MAX.⟧ */
    for (uint32_t x = 0; x < 32; x++)
        for (uint32_t y = 0; y < 32; y++)
            for (uint32_t z = 0; z < 8; z++)
                if (fluid_add_particle(world, fluid, x * 0.2, 2.0 + z * 0.2, y * 0.2,
                                       0.0, 0.0, 0.0, 1.0e-3) == UINT32_MAX) {
                    fprintf(stderr, "particle: %s\n", last_error_message());
                    world_destroy(world);
                    return 1;
                }

    /* ⟦管线在每一步都会重新读取这些值，因此它们可以在运行期间改变。|The pipeline re-reads these on every step, so they can change while it runs.⟧
       ⟦struct Bool 是一个字节：读取字段，永远不要强制转换为 int。|A struct Bool is one byte: read the field, never cast it to int.⟧ */
    if (!fluid_set_pipeline_limits(world, fluid, 1u << 20, 256, 1u << 20, 1u << 22)._0 ||
        !fluid_set_stack_mode(world, fluid, 1)._0 ||          /* ⟦1 = 每个单元一个栈|1 = one stack per cell⟧ */
        !fluid_set_step_options(world, fluid, 1, Bool_TRUE, Bool_TRUE, Bool_FALSE)._0) {
        fprintf(stderr, "options: %s\n", last_error_message());
        world_destroy(world);
        return 1;
    }

    printf("pool ready: %u particles\n", fluid_particle_count(world, fluid));

    world_destroy(world);
    return 0;
}"##;

const FL_S1_C1_RUST: &str = r##"// ⟦来自 Rust 宿主的同一个池：下面每个入口都是在此声明的 C 符号|The same pool from a Rust host: every entry below is a C symbol declared here⟧
// ⟦并从世界 cdylib 链接，而且每个结构体都是 `#[repr(C)]`。|and linked from the world cdylib, and every struct is `#[repr(C)]`.⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct Bool {
    _0: u8,
}

const BOOL_TRUE: Bool = Bool { _0: 1 };
const BOOL_FALSE: Bool = Bool { _0: 0 };

const REFUSED: u32 = u32::MAX;   // ⟦被拒绝的 u32 句柄，永远不会是有效句柄|a refused u32 handle, never a valid one⟧

#[repr(C)]
#[derive(Clone, Copy)]
struct Vec3 {
    x: f64,
    y: f64,
    z: f64,
}

struct WorldHandle {
    _private: [u8; 0],
}

unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn last_error_message() -> *const core::ffi::c_char;

    fn fluid_create(world: *mut WorldHandle,
                    gravity_x: f64, gravity_y: f64, gravity_z: f64,
                    smoothing_radius: f64, gas_constant: f64, rest_density: f64,
                    viscosity: f64, surface_tension: f64) -> u32;
    fn fluid_add_particle(world: *mut WorldHandle, id: u32,
                          x: f64, y: f64, z: f64,
                          vx: f64, vy: f64, vz: f64, mass: f64) -> u32;
    fn fluid_set_pipeline_limits(world: *mut WorldHandle, id: u32,
                                 max_particles: u32, max_cells_per_axis: u32,
                                 max_cells: u32, max_pairs: u32) -> Bool;
    fn fluid_set_stack_mode(world: *mut WorldHandle, id: u32, mode: u32) -> Bool;
    fn fluid_set_step_options(world: *mut WorldHandle, id: u32, stack_mode: u32,
                              cpu_simd: Bool, cpu_parallel: Bool,
                              skip_containment: Bool) -> Bool;
    fn fluid_particle_count(world: *const WorldHandle, id: u32) -> u32;
}

fn last_error() -> String {
    unsafe {
        let text = last_error_message();
        if text.is_null() {
            return String::from("no message");
        }
        core::ffi::CStr::from_ptr(text).to_string_lossy().into_owned()
    }
}

fn main() {
    unsafe {
        let world = world_create(Vec3 { x: 0.0, y: -9.81, z: 0.0 });
        if world.is_null() {
            eprintln!("world: {}", last_error());
            return;
        }

        // ⟦h = 0.25 m, k = 2000, rho0 = 1000, mu = 0.01, sigma = 0.02.|h = 0.25 m, k = 2000, rho0 = 1000, mu = 0.01, sigma = 0.02.⟧
        let fluid = fluid_create(world, 0.0, -9.81, 0.0, 0.25, 2000.0, 1000.0, 0.01, 0.02);
        if fluid == REFUSED {
            eprintln!("fluid_create: {}", last_error());
            world_destroy(world);
            return;
        }

        // ⟦在第一步之前填充粒子云；被拒绝的插入返回 u32::MAX。|Fill the cloud before the first step; a refused insert is u32::MAX.⟧
        for x in 0..32u32 {
            for y in 0..32u32 {
                for z in 0..8u32 {
                    let index = fluid_add_particle(
                        world, fluid,
                        x as f64 * 0.2, 2.0 + z as f64 * 0.2, y as f64 * 0.2,
                        0.0, 0.0, 0.0, 1.0e-3,
                    );
                    if index == REFUSED {
                        eprintln!("particle: {}", last_error());
                        world_destroy(world);
                        return;
                    }
                }
            }
        }

        // ⟦管线在每一步都会重新读取这些值，因此它们可以在运行期间改变。|The pipeline re-reads these on every step, so they can change while it runs.⟧
        let limits = fluid_set_pipeline_limits(world, fluid, 1 << 20, 256, 1 << 20, 1 << 22);
        let stack = fluid_set_stack_mode(world, fluid, 1);          // ⟦1 = 每个单元一个栈|1 = one stack per cell⟧
        let options = fluid_set_step_options(world, fluid, 1, BOOL_TRUE, BOOL_TRUE, BOOL_FALSE);
        if limits._0 == 0 || stack._0 == 0 || options._0 == 0 {
            eprintln!("options: {}", last_error());
            world_destroy(world);
            return;
        }

        println!("pool ready: {} particles", fluid_particle_count(world, fluid));

        world_destroy(world);
    }
}
// ⟦构建：cargo build --release -p mps-jni|build: cargo build --release -p mps-jni⟧
//        ⟦rustc fluid.rs --edition 2024 -L target/release -lmps                    （Linux、macOS）|rustc fluid.rs --edition 2024 -L target/release -lmps                    (Linux, macOS)⟧
//        ⟦rustc fluid.rs --edition 2024 -L target/release -C link-arg=mps.dll.lib  （Windows）|rustc fluid.rs --edition 2024 -L target/release -C link-arg=mps.dll.lib  (Windows)⟧"##;

const FL_S2_C1: &str = r##"// ⟦世界拥有该帧：先刚体，再所有流体，最后代理读回|The world owns the frame: bodies, then every fluid, then the proxy read-back⟧
long world = worldCreate(0, -9.81, 0);
// ⟦... 创建池并加入其粒子 ...|... create the pool and add its particles ...⟧

// ⟦每个粒子一个动态球碰撞体，现在就为当前存在的粒子构建|One dynamic ball collider per particle, built now, for the particles that exist now⟧
if (!fluidEnableCollision(world, fluid, 0.1, 1))
    throw new IllegalStateException("coupling: " + abiLastErrorCode());

for (int f = 0; f < 240; f++) {
    worldStep(world, 1.0 / 60.0);                // ⟦同步、刚体步进、SPH 步进、读回|sync, rigid step, SPH step, read-back⟧
}"##;

const FL_S2_C2: &str = r##"// ⟦池拥有该帧：不需要同一个刚体步进|The pool owns the frame: no rigid body needs the same step⟧
for (int f = 0; f < 240; f++) {
    if (!fluidStep(world, fluid, 1.0 / 60.0))
        throw new IllegalStateException("fluidStep: " + abiLastErrorCode());
    // ⟦worldStep(world, 1.0 / 60.0);   <- 会让同一个池再推进一次|worldStep(world, 1.0 / 60.0);   <- would advance the same pool a second time⟧
}"##;

const FL_S3_C1: &str = r##"// ⟦每个场注册一次；每次调用返回 id，失败时为 -1|One registration per field; every call returns an id, -1 on failure⟧
long gravity = fluidForceFieldAddUniform(world, fluid, 0, -9.81, 0, 1);   // ⟦持久|persistent⟧
long wind    = fluidForceFieldAddWind(world, fluid, 6, 0, 0, 0.5, 1);    // ⟦目标 6 m/s，速率 0.5 /s|target 6 m/s, rate 0.5 /s⟧
long well    = fluidForceFieldAddPointGravity(world, fluid, 4, 5, 4, 2.0, 0.5, 1);
long swirl   = fluidForceFieldAddVortex(world, fluid, 4, 5, 4, 0, 1, 0, 1.5, 1);
if (gravity < 0 || wind < 0 || well < 0 || swirl < 0)
    throw new IllegalStateException("field: " + abiLastErrorCode());

// ⟦单步阵风：persistent = 0 会在它作用的那一步结束时丢弃它|A one-step gust: persistent = 0 drops it at the end of the step it acts on⟧
long gust = fluidForceFieldAddUniform(world, fluid, 12, 0, 0, 0);
fluidForceFieldSetMask(world, fluid, gust, 0xFFFF);                      // ⟦一个 u32：粒子 0..31|one u32: particles 0..31⟧
fluidStep(world, fluid, 1.0 / 60.0);

fluidForceFieldRemove(world, fluid, gravity);                            // ⟦否则持久场保留|persistent fields stay otherwise⟧
System.out.printf("%d fields, %d transient%n",
        fluidForceFieldCount(world, fluid), fluidForceFieldTransientCount(world, fluid));"##;

const FL_S4_C1: &str = r##"fluidSetGpuMode(world, fluid, 0);                 // ⟦0 = AUTO, 1 = OFF|0 = AUTO, 1 = OFF⟧
fluidSetGpuThreshold(world, fluid, 4096);         // ⟦粒子数 < 4096 时留在 CPU 上（默认 512）|particles < 4096 stay on the CPU (default 512)⟧
fluidSetGpuAdapterPolicy(world, fluid, 0, 1, 1);  // ⟦软件关闭 / 虚拟关闭 / f32 标志忽略|software off / virtual off / f32 flag ignored⟧

fluidStep(world, fluid, 1.0 / 60.0);

// ⟦开关只是许可；这份报告才是答案|The switch is permission; this report is the answer⟧
MemorySegment backend = arena.allocate(16);       // ⟦FluidBackendReport: u32, u8, u32, u8|FluidBackendReport: u32, u8, u32, u8⟧
if (!fluidGetBackend(world, fluid, backend.address()))
    throw new IllegalStateException("backend: " + abiLastErrorCode());
int     code      = backend.get(ValueLayout.JAVA_INT, 0);
boolean onGpu     = backend.get(ValueLayout.JAVA_BYTE, 4) != 0;
int     reason    = backend.get(ValueLayout.JAVA_INT, 8);
boolean hasDevice = backend.get(ValueLayout.JAVA_BYTE, 12) != 0;
System.out.printf("backend=%d gpu=%b reason=%d device=%b%n", code, onGpu, reason, hasDevice);

// ⟦单向：锁存之后，AUTO 会被 ERR_UNSUPPORTED (5) 拒绝|One-way: after a latch, AUTO is refused with ERR_UNSUPPORTED (5)⟧
fluidDisableGpu(world, fluid);
if (fluidSetGpuMode(world, fluid, 0) || abiLastErrorCode() != 5)
    throw new IllegalStateException("the latch must refuse AUTO");"##;

const FL_S5_C1: &str = r##"// ⟦一次读取一个粒子：位置、速度、密度和压力|One particle at a time: position, velocity, density and pressure⟧
MemorySegment p = arena.allocate(24), v = arena.allocate(24);
MemorySegment rho = arena.allocate(8), pressure = arena.allocate(8);
if (!fluidReadParticleState(world, fluid, 0,
        p.address(), v.address(), rho.address(), pressure.address()))
    throw new IllegalStateException("particle 0: " + abiLastErrorCode());

// ⟦整个粒子云按列读取：n = min(粒子数, 容量)|The whole cloud as columns: n = min(particle count, capacity)⟧
int n = fluidParticleCount(world, fluid);
MemorySegment pos  = arena.allocate(24L * n, 8);     // ⟦每个粒子 3 个 f64|3 f64 per particle⟧
MemorySegment mass = arena.allocate(8L * n, 8);
int written = fluidReadSoaVector(world, fluid, 0 /* ⟦position|position⟧ */, pos.address(), n);
fluidReadSoaScalar(world, fluid, 3 /* ⟦mass|mass⟧ */, mass.address(), n);
System.out.printf("%d of %d particles streamed%n", written, n);

// ⟦上一步做了什么（FluidPipelineStats，80 字节）|What the last step did (FluidPipelineStats, 80 bytes)⟧
MemorySegment stats = arena.allocate(80);
if (!fluidGetPipelineStats(world, fluid, stats.address()))
    throw new IllegalStateException("stats: " + abiLastErrorCode());
long simulated = stats.get(ValueLayout.JAVA_LONG, 0);    // ⟦particles|particles⟧
long pairs     = stats.get(ValueLayout.JAVA_LONG, 8);    // ⟦相邻粒子对|neighbour pairs⟧
int  backendId = stats.get(ValueLayout.JAVA_INT, 72);    // ⟦0 标量 / 1 SIMD / 2 并行 / 3 GPU|0 scalar / 1 SIMD / 2 parallel / 3 GPU⟧
System.out.printf("particles=%d pairs=%d backend=%d%n", simulated, pairs, backendId);

// ⟦只有上一步在设备上运行时该设备才存在（FluidGpuDetails，七个 u32）|The device exists only when the last step ran on one (FluidGpuDetails, seven u32)⟧
MemorySegment details = arena.allocate(28);
if (fluidGetGpuDetails(world, fluid, details.address()))
    System.out.printf("api=%d class=%d vendor=0x%04x precision=%d nameBytes=%d%n",
            details.get(ValueLayout.JAVA_INT, 0),
            details.get(ValueLayout.JAVA_INT, 4),
            details.get(ValueLayout.JAVA_INT, 8),
            details.get(ValueLayout.JAVA_INT, 12),
            details.get(ValueLayout.JAVA_INT, 20));"##;

/// SPH fluid and the particle pipeline — one pool followed end to end.
///
/// Prose lives in `i18n/locales/*.ftl` (`fl-*`); the code lives in the
/// constants above so a snippet can never be mangled by the i18n pipeline.
pub fn FluidTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-fluid", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("fl-tag") } }
                h1 { class: "page-title", { t!("fl-title") } }
                p { class: "page-desc", { t!("fl-desc") } }
            }
            div { class: "page-index", "T·15" }
        }

        // ── Opening ─────────────────────────────────────────────────────
        div { class: "section-card",
            p { class: "p-lead", { t!("fl-intro") } }
        }

        // ── 1. The pool and its cloud ───────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("fl-s1-title") } }
            p { class: "p-lead", { t!("fl-s1-p1") } }
            p { class: "p-muted", { t!("fl-s1-p2") } }
            // The same pool in four hosts: C, Java/JNI, Java/FFM and Rust.
            div { class: "code-lang-group",
                pre { "data-lang": "c", code { { crate::code_loc::loc(FL_S1_C1_C) } } }
                pre { "data-lang": "jni", code { { crate::code_loc::loc(FL_S1_C1) } } }
                pre { "data-lang": "ffm", code { { crate::code_loc::loc(FL_S1_FFM) } } }
                pre { "data-lang": "rust", code { { crate::code_loc::loc(FL_S1_C1_RUST) } } }
            }
            p { class: "p-muted", { t!("fl-s1-p3") } }
        }

        // ── 2. Stepping ─────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("fl-s2-title") } }
            p { class: "p-lead", { t!("fl-s2-p1") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(FL_S2_C1) } } }
            }
            p { class: "p-muted", { t!("fl-s2-p2") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(FL_S2_C2) } } }
            }
            p { class: "p-muted", { t!("fl-s2-p3") } }
        }

        // ── 3. Force fields ─────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("fl-s3-title") } }
            p { class: "p-lead", { t!("fl-s3-p1") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(FL_S3_C1) } } }
            }
            p { class: "p-muted", { t!("fl-s3-p2") } }
        }

        // ── 4. GPU switch and reason codes ──────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("fl-s4-title") } }
            p { class: "p-lead", { t!("fl-s4-p1") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(FL_S4_C1) } } }
            }
            p { class: "p-lead", { t!("fl-s4-p2") } }
            p { class: "p-muted", { t!("fl-s4-p3") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("fl-s4-t-h1") } }
                        th { { t!("fl-s4-t-h2") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("fl-s4-t-r1c1") } }
                            td { { t!("fl-s4-t-r1c2") } }
                        }
                        tr {
                            td { { t!("fl-s4-t-r2c1") } }
                            td { { t!("fl-s4-t-r2c2") } }
                        }
                        tr {
                            td { { t!("fl-s4-t-r3c1") } }
                            td { { t!("fl-s4-t-r3c2") } }
                        }
                        tr {
                            td { { t!("fl-s4-t-r4c1") } }
                            td { { t!("fl-s4-t-r4c2") } }
                        }
                        tr {
                            td { { t!("fl-s4-t-r5c1") } }
                            td { { t!("fl-s4-t-r5c2") } }
                        }
                        tr {
                            td { { t!("fl-s4-t-r6c1") } }
                            td { { t!("fl-s4-t-r6c2") } }
                        }
                        tr {
                            td { { t!("fl-s4-t-r7c1") } }
                            td { { t!("fl-s4-t-r7c2") } }
                        }
                        tr {
                            td { { t!("fl-s4-t-r8c1") } }
                            td { { t!("fl-s4-t-r8c2") } }
                        }
                        tr {
                            td { { t!("fl-s4-t-r9c1") } }
                            td { { t!("fl-s4-t-r9c2") } }
                        }
                        tr {
                            td { { t!("fl-s4-t-r10c1") } }
                            td { { t!("fl-s4-t-r10c2") } }
                        }
                        tr {
                            td { { t!("fl-s4-t-r11c1") } }
                            td { { t!("fl-s4-t-r11c2") } }
                        }
                        tr {
                            td { { t!("fl-s4-t-r12c1") } }
                            td { { t!("fl-s4-t-r12c2") } }
                        }
                    }
                }
            }
            p { class: "p-muted", { t!("fl-s4-p4") } }
        }

        // ── 5. Read-back ────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("fl-s5-title") } }
            p { class: "p-lead", { t!("fl-s5-p1") } }
            p { class: "p-muted", { t!("fl-s5-p2") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(FL_S5_C1) } } }
            }
            p { class: "p-muted", { t!("fl-s5-p3") } }
            p { class: "p-muted", { t!("fl-s5-p4") } }
        }

        // ── 6. Pitfalls ─────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("fl-s6-title") } }
            ul { class: "ul-plain",
                li { { t!("fl-s6-ul1-1") } }
                li { { t!("fl-s6-ul1-2") } }
                li { { t!("fl-s6-ul1-3") } }
                li { { t!("fl-s6-ul1-4") } }
                li { { t!("fl-s6-ul1-5") } }
                li { { t!("fl-s6-ul1-6") } }
                li { { t!("fl-s6-ul1-7") } }
            }
        }

        }
    }
}
