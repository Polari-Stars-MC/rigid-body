use dioxus::prelude::*;
use dioxus_i18n::t;

// The snippets stay in module-level constants: a literal inside `rsx!` is parsed
// as a format string, so a C or Java brace would start an interpolation. Every C
// name below is a published entry of the generated header (`include/rigid_body.h`).
// The JNI blocks call published methods of `MPSNative` (mps-jni); the FFM block
// reaches the same C entries through `Linker` and `SymbolLookup`.
//
// There is no generated FFM wrapper for a BalloonDesc: the FFM block below spells
// the 72-byte C layout out by hand and probes `abi_supports_ffm` before calling it.

const BL_S1_C: &str = r##"// ⟦一次调用：一个闭合的 UV 球壳，加上其内部压力场。|One call: a closed UV-sphere shell plus its internal pressure field.⟧
// ⟦（世界来自配方章节 T·1。）|(The world comes from the recipe chapter, T·1.)⟧
#include <stdint.h>

struct BalloonDesc desc = {
    .rings = 12,                 // ⟦两极之间的纬度环（>= 2）|latitude rings between the poles (>= 2)⟧
    .segments = 16,              // ⟦每个环的经度分段数（>= 3）|longitude segments per ring (>= 3)⟧
    .center = { 0.0, 1.5, 0.0 }, // ⟦壳中心的世界位置|world position of the shell centre⟧
    .radius = 1.0,               // ⟦米|metres⟧
    .particle_mass = 0.02,       // ⟦12 * 16 + 2 = 194 个粒子 -> 3.88 kg 壳|12 * 16 + 2 = 194 particles -> 3.88 kg shell⟧
    .edge_compliance = 1.0e-4,   // ⟦每个壳边的 XPBD 柔度|XPBD compliance on every shell edge⟧
    .pressure = 900.0,           // ⟦初始内部压力，力 / 面积|initial internal pressure, force / area⟧
    .iterations = 8,             // ⟦每个 XPBD 子步的 Gauss-Seidel 遍数|Gauss-Seidel passes per XPBD substep⟧
};

uint32_t balloon = soft_balloon_create(world, desc);
if (balloon == UINT32_MAX) {     // ⟦last_error_code() 指出被拒绝的参数|last_error_code() names the refused argument⟧
}"##;

const BL_S1_JNI: &str = r##"// ⟦org.polaris2023.mps.MPSNative 是已发布的 JNI 接口，静态导入。|org.polaris2023.mps.MPSNative is the published JNI surface, statically imported.⟧
// ⟦BalloonDesc 按值传递：一次 Java 调用即可填满每个字段。|BalloonDesc is passed by value: one Java call fills every field.⟧
// ⟦（世界来自配方章节 T·1。）|(The world comes from the recipe chapter, T·1.)⟧
long created = softBalloonCreate(world, 12, 16, 0, 1.5, 0, 1.0, 0.02, 1.0e-4, 900.0, 8);
if (created < 0) throw new IllegalStateException("balloon: " + abiLastErrorCode());

int balloon = (int) created;     // ⟦密集 SoftBodyId；softBody* 入口接收 int|dense SoftBodyId; the softBody* entries take int⟧"##;

const BL_S1_FFM: &str = r##"// ⟦BalloonFfm.java -- 通过 java.lang.foreign 的创建调用，没有 JNI 包装。|BalloonFfm.java -- the create call through java.lang.foreign, no JNI wrapper.⟧
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.MemoryLayout;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.SymbolLookup;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

public final class BalloonFfm {
    private static final Linker LINKER = Linker.nativeLinker();

    private static final MemoryLayout VEC3 = MemoryLayout.structLayout(
            JAVA_DOUBLE.withName("x"), JAVA_DOUBLE.withName("y"), JAVA_DOUBLE.withName("z"));

    // ⟦struct BalloonDesc：u32 rings、u32 segments、Vec3 center、四个 f64，|struct BalloonDesc: u32 rings, u32 segments, Vec3 center, four f64,⟧
    // ⟦u32 iterations，然后是四个字节的尾部填充；总共 72 字节。|u32 iterations, then four bytes of tail padding; 72 bytes in total.⟧
    private static final MemoryLayout DESC = MemoryLayout.structLayout(
            JAVA_INT.withName("rings"),
            JAVA_INT.withName("segments"),
            VEC3.withName("center"),
            JAVA_DOUBLE.withName("radius"),
            JAVA_DOUBLE.withName("particle_mass"),
            JAVA_DOUBLE.withName("edge_compliance"),
            JAVA_DOUBLE.withName("pressure"),
            JAVA_INT.withName("iterations"),
            MemoryLayout.paddingLayout(4));

    private static MethodHandle fn(SymbolLookup lib, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(), fd);
    }

    public static void main(String[] args) throws Throwable {
        try (Arena arena = Arena.ofConfined()) {
            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(args[0]), arena);

            // ⟦先探测：struct Bool 是一个字节。|Probe first: struct Bool is one byte.⟧
            MethodHandle supports = fn(lib, "abi_supports_ffm", FunctionDescriptor.of(JAVA_BYTE));
            if ((byte) supports.invokeExact() != 1)
                throw new IllegalStateException("no FFM surface in " + args[0]);

            MemorySegment gravity = arena.allocate(VEC3);
            gravity.set(JAVA_DOUBLE, 0, 0.0);
            gravity.set(JAVA_DOUBLE, 8, -9.81);
            gravity.set(JAVA_DOUBLE, 16, 0.0);
            MethodHandle worldCreate = fn(lib, "world_create", FunctionDescriptor.of(ADDRESS, VEC3));
            MemorySegment world = (MemorySegment) worldCreate.invokeExact(gravity);
            MethodHandle worldDestroy = fn(lib, "world_destroy", FunctionDescriptor.ofVoid(ADDRESS));

            MemorySegment desc = arena.allocate(DESC);
            desc.set(JAVA_INT, 0, 12);                       // ⟦rings|rings⟧
            desc.set(JAVA_INT, 4, 16);                       // ⟦segments|segments⟧
            desc.set(JAVA_DOUBLE, 8, 0.0);                   // ⟦center.x|center.x⟧
            desc.set(JAVA_DOUBLE, 16, 1.5);                  // ⟦center.y|center.y⟧
            desc.set(JAVA_DOUBLE, 24, 0.0);                  // ⟦center.z|center.z⟧
            desc.set(JAVA_DOUBLE, 32, 1.0);                  // ⟦半径|radius⟧
            desc.set(JAVA_DOUBLE, 40, 0.02);                 // ⟦particle_mass|particle_mass⟧
            desc.set(JAVA_DOUBLE, 48, 1.0e-4);               // ⟦edge_compliance|edge_compliance⟧
            desc.set(JAVA_DOUBLE, 56, 900.0);                // ⟦pressure|pressure⟧
            desc.set(JAVA_INT, 64, 8);                       // ⟦iterations|iterations⟧

            // ⟦u32 返回值存放在 int 中：0xFFFFFFFF 是拒绝值。|u32 return held in an int: 0xFFFFFFFF is the refusal.⟧
            MethodHandle create = fn(lib, "soft_balloon_create",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, DESC));
            int balloon = (int) create.invokeExact(world, desc);
            if (balloon == -1) throw new IllegalStateException("balloon");
            System.out.println("balloon id " + balloon);
            worldDestroy.invokeExact(world);
        }
    }
}"##;

const BL_S2_C: &str = r##"// ⟦充气：压力是单位面积上的力，沿面法线向外推。|Pump up: pressure is force per area, pushed outward along the face normals.⟧
if (!soft_body_set_pressure(world, balloon, 1200.0)._0) {
    // ⟦last_error_code()|last_error_code()⟧
}

// ⟦放气：任何 <= 0 的值都会禁用该场；clear_pressure 会移除它。|Vent: any value <= 0 disables the field; clear_pressure removes it.⟧
if (!soft_body_set_pressure(world, balloon, 0.0)._0) {
    // ⟦last_error_code()|last_error_code()⟧
}
if (!soft_body_clear_pressure(world, balloon)._0) {
    // ⟦last_error_code()|last_error_code()⟧
}"##;

const BL_S3_C: &str = r##"// ⟦没有软体浮力入口：升力是重量与|There is no soft-body buoyancy entry: lift is the net of weight and the⟧
// ⟦排开空气的差值，写入该体自身的重力向量一次。|displaced air, written once into the body's own gravity vector.⟧
//   ⟦net a = g * (rho_air * V / m - 1),  V = 4/3 * pi * r^3|net a = g * (rho_air * V / m - 1),  V = 4/3 * pi * r^3⟧
//   ⟦r = 1 m -> V = 4.18879 m^3; rho_air = 1.225 kg/m^3 -> 5.131 kg displaced|r = 1 m -> V = 4.18879 m^3; rho_air = 1.225 kg/m^3 -> 5.131 kg displaced⟧
//   ⟦m = 194 * 0.02 = 3.88 kg -> 净 = 3.16 m/s^2 向上|m = 194 * 0.02 = 3.88 kg -> net = 3.16 m/s^2 upward⟧
if (!soft_body_set_gravity(world, balloon, (struct Vec3){ 0.0, 3.16, 0.0 })._0) {
    // ⟦last_error_code()|last_error_code()⟧
}"##;

const BL_S4_C: &str = r##"// ⟦风：对每个自由粒子施加恒定加速度，再加上线性阻力。|Wind: a constant acceleration on every free particle plus linear drag.⟧
if (!soft_body_apply_wind(world, balloon, (struct Vec3){ 1.5, 0.0, 0.0 }, 0.4)._0) {
    // ⟦last_error_code()|last_error_code()⟧
}

// ⟦让它上升一秒，然后把底部极点系留在当前位置。|Let it rise for a second, then tether the bottom pole where it is now.⟧
for (int frame = 0; frame < 60; ++frame) {
    world_step(world, 1.0 / 60.0);
}

int particles = 12 * 16 + 2;         // ⟦每个环顶点一个粒子，再加两个极点|one particle per ring vertex, plus two poles⟧
struct Vec3 pos[12 * 16 + 2];
soft_body_read_particles(world, balloon, pos, NULL, particles);

uint32_t bottom = particles - 1;    // ⟦底部极点是最后一个壳粒子|the bottom pole is the last shell particle⟧

struct RigidBodyBuilderHandle *anchor_builder =
    rigid_body_builder_create(BodyStatus_Fixed);
RigidBodyHandleRaw anchor =
    world_insert_rigid_body(world, rigid_body_builder_build(anchor_builder));
if (!soft_body_attach_particle(world, balloon, bottom, anchor, pos[bottom])._0) {
    // ⟦last_error_code()|last_error_code()⟧
}"##;

const BL_S5_C: &str = r##"// ⟦放气、停止风、解开系绳并恢复重力。|Vent, stop the wind, release the tether and restore weight.⟧
soft_body_set_pressure(world, balloon, 0.0);
soft_body_clear_wind(world, balloon);
soft_body_detach_particle(world, balloon, 12 * 16 + 1);
soft_body_set_gravity(world, balloon, (struct Vec3){ 0.0, -9.81, 0.0 });
soft_body_set_damping(world, balloon, 0.1);

// ⟦壳可以落上去的地面：一个固定半空间，加上逐粒子代理。|A floor the shell can land on: a fixed half-space plus per-particle proxies.⟧
struct RigidBodyBuilderHandle *floor_builder =
    rigid_body_builder_create(BodyStatus_Fixed);
RigidBodyHandleRaw floor =
    world_insert_rigid_body(world, rigid_body_builder_build(floor_builder));
world_insert_collider_with_parent(world,
    collider_builder_build(collider_builder_create_halfspace(
        (struct Vec3){ 0.0, 1.0, 0.0 })),
    floor);
soft_body_enable_collision(world, balloon, 0.05, Bool_TRUE);

// ⟦读取高度：质心是粒子位置的平均值。|Read the altitude: the centroid is the average of the particle positions.⟧
struct Vec3 min, max, centroid;
for (int frame = 0; frame < 600; ++frame) {
    world_step(world, 1.0 / 60.0);
    soft_body_read_aabb(world, balloon, &min, &max, &centroid);
    if (min.y <= 0.05) {
        break;                   // ⟦最低的粒子位于地面上|the lowest particle is on the floor⟧
    }
}"##;

const BL_S6_JAVA: &str = r##"// ⟦BalloonScene.java — 充气、上浮、漂移、系留、放气并着陆。|BalloonScene.java — inflate, float, drift, tether, vent and land.⟧
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class BalloonScene {
    private static final int FIXED = 1;                        // ⟦BodyStatus_Fixed|BodyStatus_Fixed⟧
    private static final int RINGS = 12, SEGMENTS = 16;
    private static final int PARTICLES = RINGS * SEGMENTS + 2; // ⟦194|194⟧

    public static void main(String[] args) {
        System.load(args[0]);                                  // ⟦libmps.so / mps.dll|libmps.so / mps.dll⟧
        long world = worldCreate(0, -9.81, 0);
        try (Arena arena = Arena.ofConfined()) {
            // ⟦位于 y = 0 的固定半空间地面|A fixed half-space floor at y = 0⟧
            long floor = worldInsertRigidBody(world,
                    rigidBodyBuilderBuild(rigidBodyBuilderCreate(FIXED)));
            worldInsertColliderWithParent(world,
                    colliderBuilderBuild(colliderBuilderCreateHalfSpace(0, 1, 0)), floor);

            // ⟦一次调用构建带压壳；-1 表示被拒绝|One call builds the pressurized shell; -1 means refused⟧
            long created = softBalloonCreate(world, RINGS, SEGMENTS,
                    0, 1.5, 0, 1.0, 0.02, 1.0e-4, 900.0, 8);
            if (created < 0) fail("balloon");
            int balloon = (int) created;

            // ⟦壳比它所排开的空气更轻：净重力向上|The shell is lighter than the air it displaces: net gravity points up⟧
            if (!softBodySetGravity(world, balloon, 0, 3.16, 0)) fail("buoyancy");
            if (!softBodyApplyWind(world, balloon, 1.5, 0, 0, 0.4)) fail("wind");
            if (!softBodyEnableCollision(world, balloon, 0.05, 1)) fail("collision");

            // ⟦自由上升一秒，然后系留底部极点|One second of free ascent, then tether the bottom pole⟧
            for (int frame = 0; frame < 60; frame++)
                worldStep(world, 1.0 / 60.0);

            MemorySegment pos = arena.allocate(24L * PARTICLES, 8);
            if (softBodyReadParticles(world, balloon, pos.address(), 0, PARTICLES) != PARTICLES)
                fail("read particles");
            long b = 24L * (PARTICLES - 1);                    // ⟦底部极点|bottom pole⟧
            double tx = pos.get(ValueLayout.JAVA_DOUBLE, b);
            double ty = pos.get(ValueLayout.JAVA_DOUBLE, b + 8);
            double tz = pos.get(ValueLayout.JAVA_DOUBLE, b + 16);
            if (!softBodyAttachParticle(world, balloon, PARTICLES - 1,
                    floor, tx, ty, tz)) fail("tether");

            // ⟦系留漂移两秒|Two seconds of moored drift⟧
            for (int frame = 0; frame < 120; frame++)
                worldStep(world, 1.0 / 60.0);

            // ⟦放气、松开、恢复重力；壳下落|Vent, release, restore weight; the shell falls⟧
            if (!softBodySetPressure(world, balloon, 0)) fail("vent");
            if (!softBodyClearWind(world, balloon)) fail("wind off");
            if (!softBodyDetachParticle(world, balloon, PARTICLES - 1)) fail("release");
            if (!softBodySetGravity(world, balloon, 0, -9.81, 0)) fail("weight");
            if (!softBodySetDamping(world, balloon, 0.1)) fail("damping");

            MemorySegment min = arena.allocate(24), max = arena.allocate(24),
                    centroid = arena.allocate(24);
            for (int frame = 0; frame < 600; frame++) {
                worldStep(world, 1.0 / 60.0);
                if (!softBodyReadAabb(world, balloon,
                        min.address(), max.address(), centroid.address()))
                    fail("aabb");
                if (min.get(ValueLayout.JAVA_DOUBLE, 8) <= 0.05) break;
            }
            System.out.printf("centroid %.3f m, lowest point %.3f m%n",
                    centroid.get(ValueLayout.JAVA_DOUBLE, 8),
                    min.get(ValueLayout.JAVA_DOUBLE, 8));
        } finally {
            worldDestroy(world);
        }
    }

    private static void fail(String what) {
        throw new IllegalStateException(what + ": " + abiLastErrorCode());
    }
}"##;

const BL_S1_RUST: &str = r##"// ⟦balloon.rs - 通过 C ABI 的一次创建调用；世界来自配方|balloon.rs - the one create call through the C ABI; the world is the recipe⟧
// ⟦章节的，但在这里创建，因此该帧可独立运行。|chapter's, created here so the frame runs on its own.⟧
// ⟦构建：rustc balloon.rs -L target/release|Build: rustc balloon.rs -L target/release⟧
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Vec3 { x: f64, y: f64, z: f64 }

// ⟦头文件也发布了 struct Bool；这个创建调用不接收标志。|The header publishes struct Bool too; this create call takes no flag.⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct Bool { _0: u8 }

#[repr(C)]
struct WorldHandle { _private: [u8; 0] }

// ⟦BalloonDesc 为 72 字节：两个 u32、一个 Vec3、四个 f64、一个 u32，以及尾部填充。|BalloonDesc is 72 bytes: two u32, a Vec3, four f64, one u32, tail padding.⟧
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct BalloonDesc {
    rings: u32,
    segments: u32,
    center: Vec3,
    radius: f64,
    particle_mass: f64,
    edge_compliance: f64,
    pressure: f64,
    iterations: u32,
}

#[link(name = "mps")]
unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn soft_balloon_create(world: *mut WorldHandle, desc: BalloonDesc) -> u32;
    fn last_error_code() -> u32;
}

fn v3(x: f64, y: f64, z: f64) -> Vec3 { Vec3 { x, y, z } }

fn main() {
    // ⟦SAFETY：世界 cdylib 在整个进程生命周期内已加载，并且|SAFETY: the world cdylib is loaded for the process lifetime, and the⟧
    // ⟦句柄都来自本函数中对此世界的创建调用。|handle below comes from a create call on this world in this function.⟧
    unsafe {
        let world = world_create(v3(0.0, -9.81, 0.0));
        if world.is_null() { return; }

        let desc = BalloonDesc {
            rings: 12,                 // ⟦两极之间的纬度环（>= 2）|latitude rings between the poles (>= 2)⟧
            segments: 16,              // ⟦每个环的经度分段数（>= 3）|longitude segments per ring (>= 3)⟧
            center: v3(0.0, 1.5, 0.0), // ⟦壳中心的世界位置|world position of the shell centre⟧
            radius: 1.0,               // ⟦米|metres⟧
            particle_mass: 0.02,       // ⟦12 * 16 + 2 = 194 个粒子 -> 3.88 kg 壳|12 * 16 + 2 = 194 particles -> 3.88 kg shell⟧
            edge_compliance: 1.0e-4,   // ⟦每个壳边的 XPBD 柔度|XPBD compliance on every shell edge⟧
            pressure: 900.0,           // ⟦初始内部压力，力 / 面积|initial internal pressure, force / area⟧
            iterations: 8,             // ⟦每个 XPBD 子步的 Gauss-Seidel 遍数|Gauss-Seidel passes per XPBD substep⟧
        };
        let balloon = soft_balloon_create(world, desc);
        if balloon == u32::MAX {       // ⟦last_error_code() 指出被拒绝的参数|last_error_code() names the refused argument⟧
            println!("balloon: {}", last_error_code());
            world_destroy(world);
            return;
        }
        println!("balloon id {}", balloon);
        world_destroy(world);
    }
}"##;

/// A balloon that floats — one call, its pressure, its buoyancy, wind, a tether,
/// and the vent that lands it.
///
/// Prose lives in `i18n/locales/*.ftl` (`bl-*`); the code lives in the constants
/// above so a snippet can never be mangled by the i18n pipeline. The JNI names are
/// published entries of `MPSNative`; the FFM block down-calls the generated
/// header's C entries, and no name is invented.
pub fn BalloonTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-balloon", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("bl-tag") } }
                h1 { class: "page-title", { t!("bl-title") } }
                p { class: "page-desc", { t!("bl-desc") } }
            }
            div { class: "page-index", "T·47" }
        }

        // ── Opening ─────────────────────────────────────────────────────
        div { class: "section-card",
            p { class: "p-lead", { t!("bl-intro") } }
        }

        // ── 1. The descriptor and the shell ─────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("bl-s1-title") } }
            p { class: "p-lead", { t!("bl-s1-p1") } }
            p { class: "p-muted", { t!("bl-s1-p2") } }

            div { class: "code-lang-group",
                pre { "data-lang": "c", code { { crate::code_loc::loc(BL_S1_C) } } }
                pre { "data-lang": "jni", code { { crate::code_loc::loc(BL_S1_JNI) } } }
                pre { "data-lang": "ffm", code { { crate::code_loc::loc(BL_S1_FFM) } } }
                pre { "data-lang": "rust", code { { crate::code_loc::loc(BL_S1_RUST) } } }
            }

            div { class: "callout-note",
                p { { t!("bl-s1-ffm") } }
            }

            p { class: "p-muted", { t!("bl-s1-p3") } }
        }

        // ── 2. Pressure and the skin ────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("bl-s2-title") } }
            p { class: "p-lead", { t!("bl-s2-p1") } }
            p { class: "p-muted", { t!("bl-s2-p2") } }
            p { class: "p-muted", { t!("bl-s2-p3") } }

            div { class: "code-block",
                pre { code { { crate::code_loc::loc(BL_S2_C) } } }
            }

            p { class: "p-muted", { t!("bl-s2-p4") } }
        }

        // ── 3. Buoyancy as net gravity ──────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("bl-s3-title") } }
            p { class: "p-lead", { t!("bl-s3-p1") } }
            p { class: "p-muted", { t!("bl-s3-p2") } }

            div { class: "code-block",
                pre { code { { crate::code_loc::loc(BL_S3_C) } } }
            }

            p { class: "p-muted", { t!("bl-s3-p3") } }
        }

        // ── 4. Wind and the tether ──────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("bl-s4-title") } }
            p { class: "p-lead", { t!("bl-s4-p1") } }
            p { class: "p-muted", { t!("bl-s4-p2") } }

            div { class: "code-block",
                pre { code { { crate::code_loc::loc(BL_S4_C) } } }
            }

            p { class: "p-muted", { t!("bl-s4-p3") } }
        }

        // ── 5. Vent and land ────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("bl-s5-title") } }
            p { class: "p-lead", { t!("bl-s5-p1") } }
            p { class: "p-muted", { t!("bl-s5-p2") } }

            div { class: "code-block",
                pre { code { { crate::code_loc::loc(BL_S5_C) } } }
            }

            p { class: "p-muted", { t!("bl-s5-p3") } }
        }

        // ── 6. The complete program ─────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("bl-s6-title") } }
            p { class: "p-lead", { t!("bl-s6-p1") } }

            div { class: "code-block",
                pre { code { { crate::code_loc::loc(BL_S6_JAVA) } } }
            }

            p { class: "p-muted", { t!("bl-s6-p2") } }
            p { class: "p-muted", { t!("bl-s6-p3") } }
        }


        // ── 7. The experiment binaries ──────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("bl-s7-title") } }
            p { { t!("bl-s7-p1") } }
            p { class: "p-muted", { t!("bl-s7-p2") } }
            p { class: "p-muted", { t!("bl-s7-p3") } }
        }

        }
    }
}
