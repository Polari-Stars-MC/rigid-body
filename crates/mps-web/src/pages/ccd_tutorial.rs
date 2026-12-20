use dioxus::prelude::*;
use dioxus_i18n::t;

// The snippets stay in module-level constants: a literal inside `rsx!` is parsed
// as a format string, so a brace in C or Java would start an interpolation.
// Every C name below is a published entry of the generated header
// (`include/rigid_body.h`); every Java name is the JNI surface of `mps-jni`.
// The arithmetic and the 400 m/s solver cap are the ones the engine actually
// implements, not values copied from a design note.

const CCD_S1_C1: &str = r##"// ⟦900 m/s 下 1/60 s 一步的算术|The arithmetic of one 1/60 s step at 900 m/s⟧
#include <stdio.h>

int main(void) {
    double travel   = 900.0 / 60.0;    // ⟦15.000 m|15.000 m⟧
    double walls    = travel / 0.02;   // ⟦750 面 20 mm 的墙|750 walls of 20 mm⟧
    double crossing = 0.02 / 900.0;    // ⟦22.2 微秒|22.2 microseconds⟧

    printf("%.3f m per step, %.0f walls, %.1f us to cross\n",
           travel, walls, crossing * 1e6);

    double realized = 400.0 / 60.0;    // ⟦求解器把速度限制在 400 m/s|the solver caps speed at 400 m/s⟧
    printf("%.4f m realized, %.0f wall thicknesses\n", realized, realized / 0.02);
    return 0;
}

// ⟦每步 15.000 m，750 面墙，穿越需 22.2 us|15.000 m per step, 750 walls, 22.2 us to cross⟧
// ⟦实际为 6.6667 m，333 个墙厚|6.6667 m realized, 333 wall thicknesses⟧"##;

const CCD_S2_C1: &str = r##"// ⟦Java 名称背后的 C 入口：struct Bool 与一个字节副本|The C entries behind the Java names: a struct Bool and a byte twin⟧
struct Bool enabled = rigid_body_enable_ccd(world, body, Bool_TRUE);
if (!enabled._0) { /* ⟦last_error_code()|last_error_code()⟧ */ }

if (!rigid_body_enable_ccd_flag(world, body, Bool_TRUE)) { /* ⟦同一调用，字节结果|same call, byte result⟧ */ }

uint8_t ccd = rigid_body_ccd_enabled(world, body);   // ⟦0 = 关闭，或查询失败|0 = off, or the query failed⟧
if (!ccd) { /* ⟦真正关闭时错误槽仍保持为空|a real off still leaves the error slot clear⟧ */ }

// ⟦预算属于世界，不属于刚体|The budget belongs to the world, not to the body⟧
// ⟦dt = 1/60 s，4 次求解器迭代，4 个 CCD 子步|dt = 1/60 s, 4 solver iterations, 4 CCD substeps⟧
struct Bool budget = world_set_integration_parameters(world, 1.0 / 60.0, 4, 4);
if (!budget._0) { /* ⟦last_error_code()|last_error_code()⟧ */ }"##;

const CCD_S3_C1: &str = r##"// ⟦Java：先设预算，再设刚体标志；写入后再读回两者|Java: the budget first, then the body flag; read both back after writing⟧
if (!worldSetIntegrationParameters(world, 1.0 / 60.0, 4, 4))
    throw new IllegalStateException("substeps: " + abiLastErrorCode());
if (!rigidBodyEnableCcd(world, bullet, 1))
    throw new IllegalStateException("enable: " + abiLastErrorCode());
if (!rigidBodyGetCcdEnabled(world, bullet))
    throw new IllegalStateException("readback: " + abiLastErrorCode());

// ⟦关闭预算，刚体标志不动；恢复预算即可恢复扫掠|Budget off, body flag untouched; put the budget back to restore the sweep⟧
worldSetIntegrationParameters(world, 1.0 / 60.0, 4, 0);
worldSetIntegrationParameters(world, 1.0 / 60.0, 4, 4);"##;

const CCD_S4_C1: &str = r##"// ⟦只计时 worldStep；每帧重置放在测量区域之外|Time only worldStep; the per-frame reset stands outside the measured region⟧
static long timeSteps(long world, long bullet, int frames) {
    long ns = 0;
    for (int f = 0; f < frames; f++) {
        rigidBodySetTranslation(world, bullet, 0, 0, 0, 1);
        rigidBodySetLinvel(world, bullet, 900, 0, 0, 1);
        long t0 = System.nanoTime();
        worldStep(world, 1.0 / 60.0);
        ns += System.nanoTime() - t0;
    }
    return ns;
}

long on  = timeSteps(worldOn,  bulletOn,  600);   // ⟦ccd_substeps = 4|ccd_substeps = 4⟧
long off = timeSteps(worldOff, bulletOff, 600);   // ⟦ccd_substeps = 0|ccd_substeps = 0⟧
System.out.printf("ccd on : %.3f ms/step%n", on  / 6.0e8);
System.out.printf("ccd off: %.3f ms/step%n", off / 6.0e8);"##;

const CCD_S6_C1: &str = r##"// ⟦完整场景：900 m/s 的子弹射向 20 mm 的墙，先开 CCD 再关|Complete scene: a 900 m/s bullet against a 20 mm wall, CCD on then off⟧
long world = worldCreate(0, 0, 0);
try (Arena arena = Arena.ofConfined()) {
    // ⟦1. 子弹：动态，直径 10 mm|1. The bullet: dynamic, 10 mm diameter⟧
    long builder = rigidBodyBuilderCreate(0);            // ⟦BodyStatus_Dynamic|BodyStatus_Dynamic⟧
    rigidBodyBuilderSetTranslation(builder, 0, 0, 0);
    rigidBodyBuilderSetLinvel(builder, 900, 0, 0);
    long bullet = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
    if (bullet < 0) throw new IllegalStateException("bullet: " + abiLastErrorCode());
    if (worldInsertColliderWithParent(world, colliderBuilderBuild(
            colliderBuilderCreateSphere(0, 0, 0, 0.005)), bullet) < 0)
        throw new IllegalStateException("bullet collider: " + abiLastErrorCode());

    // ⟦2. 墙：厚 20 mm，无父级，因此永不移动|2. The wall: 20 mm thick, parentless, so it never moves⟧
    if (worldInsertCollider(world, colliderBuilderBuild(
            colliderBuilderCreateObb(4, 0, 0, 0.01, 1, 1, 0, 0, 0, 1))) < 0)
        throw new IllegalStateException("wall: " + abiLastErrorCode());

    // ⟦3. CCD：四个子步和子弹标志|3. CCD: four substeps and the bullet flag⟧
    if (!worldSetIntegrationParameters(world, 1.0 / 60.0, 4, 4))
        throw new IllegalStateException("substeps: " + abiLastErrorCode());
    if (!rigidBodyEnableCcd(world, bullet, 1))
        throw new IllegalStateException("enable: " + abiLastErrorCode());

    // ⟦4. 先开 CCD 射击一次，再把预算设为零重复同一发射|4. One shot with CCD, then the same shot with the budget at zero⟧
    MemorySegment x = arena.allocate(24);
    worldStep(world, 1.0 / 60.0);
    rigidBodyGetTranslationOut(world, bullet, x.address());
    System.out.printf("ccd on : x = %.4f m%n", x.get(ValueLayout.JAVA_DOUBLE, 0));

    rigidBodySetTranslation(world, bullet, 0, 0, 0, 1);
    rigidBodySetLinvel(world, bullet, 900, 0, 0, 1);
    worldSetIntegrationParameters(world, 1.0 / 60.0, 4, 0);
    worldStep(world, 1.0 / 60.0);
    rigidBodyGetTranslationOut(world, bullet, x.address());
    System.out.printf("ccd off: x = %.4f m%n", x.get(ValueLayout.JAVA_DOUBLE, 0));
} finally {
    worldDestroy(world);
}"##;

const CCD_S6_MAIN_C: &str = r##"// ⟦完整场景，C 接口：900 m/s 的子弹射向 20 mm 的墙，先开 CCD 再关。|Complete scene, C surface: a 900 m/s bullet against a 20 mm wall, CCD on then off.⟧
// ⟦构建：cc ccd.c -I crates/mps-core/include -L target/release -lmps|build: cc ccd.c -I crates/mps-core/include -L target/release -lmps⟧
#include <stdio.h>

#include "rigid_body.h"

int main(void) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, 0.0, 0.0 });
    if (world == NULL) return 1;

    /* ⟦1. 子弹：动态，直径 10 mm。|1. The bullet: dynamic, 10 mm diameter.⟧ */
    struct RigidBodyBuilderHandle *builder =
        rigid_body_builder_create(BodyStatus_Dynamic);
    rigid_body_builder_set_translation(builder, (struct Vec3){ 0.0, 0.0, 0.0 });
    rigid_body_builder_set_linvel(builder, (struct Vec3){ 900.0, 0.0, 0.0 });
    RigidBodyHandleRaw bullet =
        world_insert_rigid_body(world, rigid_body_builder_build(builder));
    if (bullet == 0) return 2;
    if (world_insert_collider_with_parent(world,
            collider_builder_build(collider_builder_create_sphere(
                (struct Sphere){ { 0.0, 0.0, 0.0 }, 0.005 })), bullet) == 0) return 3;

    /* ⟦2. 墙：厚 20 mm，无父级，因此永不移动。|2. The wall: 20 mm thick, parentless, so it never moves.⟧ */
    struct ColliderMemHandle *wall = collider_builder_build(
        collider_builder_create_obb((struct Obb){
            { 4.0, 0.0, 0.0 }, { 0.01, 1.0, 1.0 }, { 0.0, 0.0, 0.0, 1.0 } }));
    if (world_insert_collider(world, wall) == 0) return 4;

    /* ⟦3. CCD：四个子步和子弹标志。|3. CCD: four substeps and the bullet flag.⟧ */
    if (!world_set_integration_parameters(world, 1.0 / 60.0, 4, 4)._0) return 5;
    if (!rigid_body_enable_ccd(world, bullet, Bool_TRUE)._0) return 6;

    /* ⟦4. 先开 CCD 射击一次，再把预算设为零重复同一发射。|4. One shot with CCD, then the same shot with the budget at zero.⟧ */
    struct Vec3 x;
    world_step(world, 1.0 / 60.0);
    rigid_body_get_translation_out(world, bullet, &x);
    printf("ccd on : x = %.4f m\n", x.x);

    rigid_body_set_translation(world, bullet, (struct Vec3){ 0.0, 0.0, 0.0 }, Bool_TRUE);
    rigid_body_set_linvel(world, bullet, (struct Vec3){ 900.0, 0.0, 0.0 }, Bool_TRUE);
    world_set_integration_parameters(world, 1.0 / 60.0, 4, 0);
    world_step(world, 1.0 / 60.0);
    rigid_body_get_translation_out(world, bullet, &x);
    printf("ccd off: x = %.4f m\n", x.x);

    world_destroy(world);
    return 0;
}"##;

const CCD_S6_MAIN_FFM: &str = r##"// ⟦通过 java.lang.foreign 的同一发射。这里每个入口都是 C 符号；|The same shot through java.lang.foreign. Every entry is a C symbol here; the⟧
// ⟦唯一的声明是每个按值结构体的布局。|only declaration is the layout of each by-value struct.⟧
import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

public final class CcdFfm {
    static final MemoryLayout BOOL   = MemoryLayout.structLayout(JAVA_BYTE);
    static final MemoryLayout VEC3   = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
    static final MemoryLayout QUAT   = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE);
    static final MemoryLayout OBB    = MemoryLayout.structLayout(VEC3, VEC3, QUAT);    // ⟦80 字节|80 bytes⟧
    static final MemoryLayout SPHERE = MemoryLayout.structLayout(VEC3, C_DOUBLE);      // ⟦32 字节|32 bytes⟧

    public static void main(String[] args) throws Throwable {
        Linker linker = Linker.nativeLinker();
        try (Arena arena = Arena.ofConfined()) {
            // ⟦结构体返回值让句柄首先接收一个 SegmentAllocator；|A struct return makes the handle take a SegmentAllocator first;⟧
            // ⟦invokeExact 匹配静态类型，因此要按该类型绑定。|invokeExact matches the static type, so bind it as that type.⟧
            SegmentAllocator alloc = arena;
            SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(args[0]), arena);  // ⟦mps_ffm|mps_ffm⟧
            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(args[1]), arena);    // ⟦libmps|libmps⟧

            MethodHandle supportsFfm = down(linker, probe, "abi_supports_ffm",
                    FunctionDescriptor.of(BOOL));
            if (((MemorySegment) supportsFfm.invokeExact(alloc)).get(JAVA_BYTE, 0L) == 0) {
                throw new IllegalStateException("probe: no FFM surface");
            }

            MethodHandle worldCreate = down(linker, lib, "world_create",
                    FunctionDescriptor.of(ADDRESS, VEC3));
            MethodHandle builderCreate = down(linker, lib, "rigid_body_builder_create",
                    FunctionDescriptor.of(ADDRESS, JAVA_INT));
            MethodHandle setTranslation = down(linker, lib, "rigid_body_builder_set_translation",
                    FunctionDescriptor.ofVoid(ADDRESS, VEC3));
            MethodHandle setLinvel = down(linker, lib, "rigid_body_builder_set_linvel",
                    FunctionDescriptor.ofVoid(ADDRESS, VEC3));
            MethodHandle builderBuild = down(linker, lib, "rigid_body_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle insertBody = down(linker, lib, "world_insert_rigid_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle createSphere = down(linker, lib, "collider_builder_create_sphere",
                    FunctionDescriptor.of(ADDRESS, SPHERE));
            MethodHandle createObb = down(linker, lib, "collider_builder_create_obb",
                    FunctionDescriptor.of(ADDRESS, OBB));
            MethodHandle buildCollider = down(linker, lib, "collider_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle insertWithParent = down(linker, lib, "world_insert_collider_with_parent",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS, JAVA_LONG));
            MethodHandle insertCollider = down(linker, lib, "world_insert_collider",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle setParams = down(linker, lib, "world_set_integration_parameters",
                    FunctionDescriptor.of(BOOL, ADDRESS, C_DOUBLE, JAVA_INT, JAVA_INT));
            MethodHandle enableCcd = down(linker, lib, "rigid_body_enable_ccd",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_LONG, BOOL));
            MethodHandle worldStep = down(linker, lib, "world_step",
                    FunctionDescriptor.ofVoid(ADDRESS, C_DOUBLE));
            MethodHandle readOut = down(linker, lib, "rigid_body_get_translation_out",
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_LONG, ADDRESS));
            MethodHandle setBodyTranslation = down(linker, lib, "rigid_body_set_translation",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_LONG, VEC3, BOOL));
            MethodHandle setBodyLinvel = down(linker, lib, "rigid_body_set_linvel",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_LONG, VEC3, BOOL));
            MethodHandle worldDestroy = down(linker, lib, "world_destroy",
                    FunctionDescriptor.ofVoid(ADDRESS));

            MemorySegment yes = bool(arena, true);
            MemorySegment world = (MemorySegment) worldCreate.invokeExact(vec(arena, 0.0, 0.0, 0.0));

            // ⟦1. 子弹：动态，直径 10 mm。|1. The bullet: dynamic, 10 mm diameter.⟧
            MemorySegment builder = (MemorySegment) builderCreate.invokeExact(0);  // ⟦动态|Dynamic⟧
            setTranslation.invokeExact(builder, vec(arena, 0.0, 0.0, 0.0));
            setLinvel.invokeExact(builder, vec(arena, 900.0, 0.0, 0.0));
            long bullet = (long) insertBody.invokeExact(world,
                    (MemorySegment) builderBuild.invokeExact(builder));
            if (bullet == 0L) throw new IllegalStateException("bullet refused");
            MemorySegment bulletHull = (MemorySegment) createSphere.invokeExact(
                    sphere(arena, 0.0, 0.0, 0.0, 0.005));
            if ((long) insertWithParent.invokeExact(world,
                    (MemorySegment) buildCollider.invokeExact(bulletHull), bullet) == 0L) {
                throw new IllegalStateException("bullet collider refused");
            }

            // ⟦2. 墙：厚 20 mm，无父级，因此永不移动。|2. The wall: 20 mm thick, parentless, so it never moves.⟧
            MemorySegment wall = (MemorySegment) createObb.invokeExact(
                    obb(arena, 4.0, 0.0, 0.0, 0.01, 1.0, 1.0));
            if ((long) insertCollider.invokeExact(world,
                    (MemorySegment) buildCollider.invokeExact(wall)) == 0L) {
                throw new IllegalStateException("wall refused");
            }

            // ⟦3. CCD：四个子步和子弹标志。|3. CCD: four substeps and the bullet flag.⟧
            if (((MemorySegment) setParams.invokeExact(alloc, world, 1.0 / 60.0, 4, 4))
                    .get(JAVA_BYTE, 0L) == 0) throw new IllegalStateException("substeps refused");
            if (((MemorySegment) enableCcd.invokeExact(alloc, world, bullet, yes))
                    .get(JAVA_BYTE, 0L) == 0) throw new IllegalStateException("enable refused");

            // ⟦4. 先开 CCD 射击一次，再把预算设为零重复同一发射。|4. One shot with CCD, then the same shot with the budget at zero.⟧
            MemorySegment x = arena.allocate(VEC3, 8);
            worldStep.invokeExact(world, 1.0 / 60.0);
            readOut.invokeExact(world, bullet, x);
            System.out.printf("ccd on : x = %.4f m%n", x.get(C_DOUBLE, 0L));

            setBodyTranslation.invokeExact(alloc, world, bullet, vec(arena, 0.0, 0.0, 0.0), yes);
            setBodyLinvel.invokeExact(alloc, world, bullet, vec(arena, 900.0, 0.0, 0.0), yes);
            setParams.invokeExact(alloc, world, 1.0 / 60.0, 4, 0);
            worldStep.invokeExact(world, 1.0 / 60.0);
            readOut.invokeExact(world, bullet, x);
            System.out.printf("ccd off: x = %.4f m%n", x.get(C_DOUBLE, 0L));

            worldDestroy.invokeExact(world);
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

    static MemorySegment sphere(Arena arena, double cx, double cy, double cz, double radius) {
        MemorySegment s = arena.allocate(SPHERE);
        s.set(C_DOUBLE, 0L, cx);
        s.set(C_DOUBLE, 8L, cy);
        s.set(C_DOUBLE, 16L, cz);
        s.set(C_DOUBLE, 24L, radius);
        return s;
    }

    static MemorySegment obb(Arena arena, double cx, double cy, double cz,
                             double hx, double hy, double hz) {
        MemorySegment o = arena.allocate(OBB);
        o.set(C_DOUBLE, 0L, cx);
        o.set(C_DOUBLE, 8L, cy);
        o.set(C_DOUBLE, 16L, cz);
        o.set(C_DOUBLE, 24L, hx);
        o.set(C_DOUBLE, 32L, hy);
        o.set(C_DOUBLE, 40L, hz);
        o.set(C_DOUBLE, 72L, 1.0);              // ⟦quat w；i/j/k 保持为零|quat w; i/j/k stay zero⟧
        return o;
    }

    static MemorySegment bool(Arena arena, boolean value) {
        MemorySegment b = arena.allocate(BOOL);
        b.set(JAVA_BYTE, 0L, (byte) (value ? 1 : 0));
        return b;
    }
}"##;

const CCD_S6_MAIN_RUST: &str = r##"// ⟦从 Rust 宿主实现的同一发射。`enable_ccd` 返回 struct Bool，因此|The same shot from a Rust host. `enable_ccd` answers a struct Bool, so the⟧
// ⟦单字节返回值通过其字段读取，绝不当作 bool。|one-byte return value is read through its field, never as a bool.⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct Bool {
    _0: u8,
}

const BOOL_TRUE: Bool = Bool { _0: 1 };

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

#[repr(C)]
#[derive(Clone, Copy)]
struct Obb {
    center: Vec3,
    half_extents: Vec3,
    rotation: Quat,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct Sphere {
    center: Vec3,
    radius: f64,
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

const DYNAMIC: u32 = 0;

unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn world_step(world: *mut WorldHandle, delta_seconds: f64);

    fn rigid_body_builder_create(status: u32) -> *mut RigidBodyBuilderHandle;
    fn rigid_body_builder_set_translation(
        builder: *mut RigidBodyBuilderHandle,
        translation: Vec3,
    );
    fn rigid_body_builder_set_linvel(builder: *mut RigidBodyBuilderHandle, linvel: Vec3);
    fn rigid_body_builder_build(builder: *mut RigidBodyBuilderHandle) -> *mut RigidBodyMemHandle;
    fn world_insert_rigid_body(world: *mut WorldHandle, built: *mut RigidBodyMemHandle) -> u64;

    fn collider_builder_create_sphere(sphere: Sphere) -> *mut ColliderBuilderHandle;
    fn collider_builder_create_obb(obb: Obb) -> *mut ColliderBuilderHandle;
    fn collider_builder_build(builder: *mut ColliderBuilderHandle) -> *mut ColliderMemHandle;
    fn world_insert_collider_with_parent(
        world: *mut WorldHandle,
        memory_handle: *mut ColliderMemHandle,
        parent: u64,
    ) -> u64;
    fn world_insert_collider(
        world: *mut WorldHandle,
        memory_handle: *mut ColliderMemHandle,
    ) -> u64;

    fn world_set_integration_parameters(
        world: *mut WorldHandle,
        dt: f64,
        solver_iterations: u32,
        ccd_substeps: u32,
    ) -> Bool;
    fn rigid_body_enable_ccd(world: *mut WorldHandle, handle: u64, enabled: Bool) -> Bool;
    fn rigid_body_set_translation(
        world: *mut WorldHandle,
        handle: u64,
        translation: Vec3,
        wake_up: Bool,
    ) -> Bool;
    fn rigid_body_set_linvel(
        world: *mut WorldHandle,
        handle: u64,
        linvel: Vec3,
        wake_up: Bool,
    ) -> Bool;
    fn rigid_body_get_translation_out(
        world: *const WorldHandle,
        handle: u64,
        out_translation: *mut Vec3,
    );
}

fn main() {
    unsafe {
        let world = world_create(Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        });
        if world.is_null() {
            return;
        }

        // ⟦1. 子弹：动态，直径 10 mm。|1. The bullet: dynamic, 10 mm diameter.⟧
        let builder = rigid_body_builder_create(DYNAMIC);
        rigid_body_builder_set_translation(
            builder,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        rigid_body_builder_set_linvel(
            builder,
            Vec3 {
                x: 900.0,
                y: 0.0,
                z: 0.0,
            },
        );
        let bullet = world_insert_rigid_body(world, rigid_body_builder_build(builder));
        if bullet == 0 {
            return;
        }
        let bullet_hull = collider_builder_create_sphere(Sphere {
            center: Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            radius: 0.005,
        });
        if world_insert_collider_with_parent(world, collider_builder_build(bullet_hull), bullet) == 0
        {
            return;
        }

        // ⟦2. 墙：厚 20 mm，无父级，因此永不移动。|2. The wall: 20 mm thick, parentless, so it never moves.⟧
        let wall = collider_builder_create_obb(Obb {
            center: Vec3 {
                x: 4.0,
                y: 0.0,
                z: 0.0,
            },
            half_extents: Vec3 {
                x: 0.01,
                y: 1.0,
                z: 1.0,
            },
            rotation: Quat {
                i: 0.0,
                j: 0.0,
                k: 0.0,
                w: 1.0,
            },
        });
        if world_insert_collider(world, collider_builder_build(wall)) == 0 {
            return;
        }

        // ⟦3. CCD：四个子步和子弹标志。|3. CCD: four substeps and the bullet flag.⟧
        if world_set_integration_parameters(world, 1.0 / 60.0, 4, 4)._0 == 0 {
            return;
        }
        if rigid_body_enable_ccd(world, bullet, BOOL_TRUE)._0 == 0 {
            return;
        }

        // ⟦4. 先开 CCD 射击一次，再把预算设为零重复同一发射。|4. One shot with CCD, then the same shot with the budget at zero.⟧
        let mut x = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        world_step(world, 1.0 / 60.0);
        rigid_body_get_translation_out(world, bullet, &mut x);
        println!("ccd on : x = {:.4} m", x.x);

        rigid_body_set_translation(
            world,
            bullet,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            BOOL_TRUE,
        );
        rigid_body_set_linvel(
            world,
            bullet,
            Vec3 {
                x: 900.0,
                y: 0.0,
                z: 0.0,
            },
            BOOL_TRUE,
        );
        world_set_integration_parameters(world, 1.0 / 60.0, 4, 0);
        world_step(world, 1.0 / 60.0);
        rigid_body_get_translation_out(world, bullet, &mut x);
        println!("ccd off: x = {:.4} m", x.x);

        world_destroy(world);
    }
}
// ⟦构建：cargo build --release -p mps-jni|build: cargo build --release -p mps-jni⟧
//        ⟦rustc ccd.rs --edition 2024 -L target/release -lmps|rustc ccd.rs --edition 2024 -L target/release -lmps⟧"##;

/// CCD and fast projectiles — the arithmetic of tunnelling, the two switches,
/// the measured cost, and one complete bullet-versus-thin-wall scene.
///
/// Prose lives in `i18n/locales/*.ftl` (`ccd-*`); the code lives in the
/// constants above so a snippet can never be mangled by the i18n pipeline.
pub fn CcdTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-ccd", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("ccd-tag") } }
                h1 { class: "page-title", { t!("ccd-title") } }
                p { class: "page-desc", { t!("ccd-desc") } }
            }
            div { class: "page-index", "T·14" }
        }

        // ── Opening ─────────────────────────────────────────────────────
        div { class: "section-card",
            p { class: "p-lead", { t!("ccd-intro") } }
        }

        // ── 1. The arithmetic of a missed wall ──────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ccd-s1-title") } }
            p { class: "p-lead", { t!("ccd-s1-p1") } }
            p { class: "p-muted", { t!("ccd-s1-p2") } }
            p { class: "p-muted", { t!("ccd-s1-p3") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(CCD_S1_C1) } } }
            }
            p { class: "p-muted", { t!("ccd-s1-p4") } }
        }

        // ── 2. The two switches ────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ccd-s2-title") } }
            p { class: "p-lead", { t!("ccd-s2-p1") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("ccd-s2-th1") } }
                        th { { t!("ccd-s2-th2") } }
                    } }
                    tbody {
                        tr {
                            td { "rigid_body_enable_ccd / rigidBodyEnableCcd" }
                            td { { t!("ccd-s2-r1c2") } }
                        }
                        tr {
                            td { "rigid_body_enable_ccd_flag" }
                            td { { t!("ccd-s2-r2c2") } }
                        }
                        tr {
                            td { "rigid_body_ccd_enabled / rigidBodyGetCcdEnabled" }
                            td { { t!("ccd-s2-r3c2") } }
                        }
                        tr {
                            td { "world_set_integration_parameters / worldSetIntegrationParameters" }
                            td { { t!("ccd-s2-r4c2") } }
                        }
                        tr {
                            td { "world_apply_runtime_settings / worldApplyRuntimeSettings" }
                            td { { t!("ccd-s2-r5c2") } }
                        }
                    }
                }
            }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(CCD_S2_C1) } } }
            }
            p { class: "p-muted", { t!("ccd-s2-p2") } }
            p { class: "p-muted", { t!("ccd-s2-p3") } }
        }

        // ── 3. Spending the budget in the step ─────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ccd-s3-title") } }
            p { class: "p-lead", { t!("ccd-s3-p1") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(CCD_S3_C1) } } }
            }
            p { class: "p-muted", { t!("ccd-s3-p2") } }
            p { class: "p-muted", { t!("ccd-s3-p3") } }
        }

        // ── 4. The measured cost ───────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ccd-s4-title") } }
            p { class: "p-lead", { t!("ccd-s4-p1") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(CCD_S4_C1) } } }
            }
            p { class: "p-muted", { t!("ccd-s4-p2") } }
            p { class: "p-muted", { t!("ccd-s4-p3") } }
        }

        // ── 5. What CCD does not fix ───────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ccd-s5-title") } }
            p { class: "p-lead", { t!("ccd-s5-p1") } }
            ul { class: "ul-plain",
                li { { t!("ccd-s5-li1") } }
                li { { t!("ccd-s5-li2") } }
                li { { t!("ccd-s5-li3") } }
                li { { t!("ccd-s5-li4") } }
            }
            p { class: "p-muted", { t!("ccd-s5-p2") } }
        }

        // ── 6. The complete scene ──────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ccd-s6-title") } }
            p { class: "p-lead", { t!("ccd-s6-p1") } }
            p { class: "p-muted", { t!("ccd-s6-p2") } }
            div { class: "code-lang-group",
                pre { "data-lang": "c", code { { crate::code_loc::loc(CCD_S6_MAIN_C) } } }
                pre { "data-lang": "jni", code { { crate::code_loc::loc(CCD_S6_C1) } } }
                pre { "data-lang": "ffm", code { { crate::code_loc::loc(CCD_S6_MAIN_FFM) } } }
                pre { "data-lang": "rust", code { { crate::code_loc::loc(CCD_S6_MAIN_RUST) } } }
            }
        }

        }
    }
}
