use dioxus::prelude::*;
use dioxus_i18n::t;

const EX_S3_C1: &str = r##"public static native long cosmosWorldCreate(double dt, int solverIterations, int ccdSubsteps,
        int orbitIntegration, int verletSubsteps, double nBodySofteningSq);
public static native boolean cosmosWorldSetCentralBody(long world, int celestialId);
public static native int cosmosWorldAddCelestial(long world, int celestialId, int maxShDegree);
public static native long cosmosSatelliteBuilder(double mass, double px, double py, double pz,
        double vx, double vy, double vz, double radius);
public static native long cosmosWorldInsertBody(long world, long builder);
public static native int cosmosWorldStep(long world, double dt);
public static native int cosmosBodyTranslationOut(long world, long body, long outTranslation);
public static native int cosmosWorldSave(long world, byte[] path);
public static native void cosmosWorldDestroy(long world);

// ⟦dt = 1 s、8 次求解迭代、1 个 CCD 子步、2 = Yoshida4、1 个 Verlet 子步、无 n 体软化|dt = 1 s, 8 solver iterations, 1 CCD substep, 2 = Yoshida4, 1 Verlet substep, no n-body softening⟧
long world = cosmosWorldCreate(1.0, 8, 1, 2, 1, 0.0);
if (world == 0) throw new IllegalStateException("cosmos world: " + abiLastErrorCode());

cosmosWorldSetCentralBody(world, 3);       // ⟦0 = 太阳 ... 3 = 地球 ... 9 = 海王星；中心天体位于原点|0 = Sun ... 3 = Earth ... 9 = Neptune; the central body sits at the origin⟧
cosmosWorldAddCelestial(world, 3, 4);      // ⟦地球引力场，球谐展开到 4 阶|Earth gravity field, spherical harmonics to degree 4⟧

// ⟦1 t 在 7,000 km 圆轨道（约 7.546 km/s），半径 1 m|1 t in a 7,000 km circular orbit (~7.546 km/s), radius 1 m⟧
long satellite = cosmosWorldInsertBody(world,
        cosmosSatelliteBuilder(1000.0, 7.0e6, 0.0, 0.0, 0.0, 7.546e3, 0.0, 1.0));
if (satellite < 0) throw new IllegalStateException("insert: " + abiLastErrorCode());

try (Arena arena = Arena.ofConfined()) {
    MemorySegment p = arena.allocate(24);
    for (int i = 0; i < 5827; i++) {                  // ⟦约一圈轨道（T ~ 5827 s）|about one orbit (T ~ 5827 s)⟧
        int r = cosmosWorldStep(world, 1.0);           // ⟦>0 = 推进的毫秒数（1 s -> 1000）；<0 = 跳过|>0 = advanced milliseconds (1 s -> 1000); <0 = skipped⟧
        if (r < 0) { System.out.println("step " + i + " skipped (" + r + ")"); break; }
    }
    cosmosBodyTranslationOut(world, satellite, p.address());
    System.out.printf("satellite %.1f %.1f %.1f m%n",
            p.get(ValueLayout.JAVA_DOUBLE, 0),
            p.get(ValueLayout.JAVA_DOUBLE, 8),
            p.get(ValueLayout.JAVA_DOUBLE, 16));
}

byte[] path = "/var/tmp/mission.mps".getBytes(java.nio.charset.StandardCharsets.UTF_8);  // ⟦必须是绝对路径|must be absolute⟧
int rc = cosmosWorldSave(world, path);              // ⟦1013 非绝对路径 / 1015 无法表示|1013 not absolute / 1015 not representable⟧
if (rc != 0) System.out.println("save refused: " + rc);

cosmosWorldDestroy(world);"##;

// The same orbit on the C ABI: cosmos.h only, one builder, 5827 one-second steps.
const EX_S3_C1_C: &str = r##"/* ⟦satellite.c - 通过 C ABI 的一圈轨道。|satellite.c - one orbit through the C ABI.⟧ */
#include "cosmos.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>

int main(void) {
    /* ⟦dt 1 s、8 次求解迭代、1 个 CCD 子步、2 = Yoshida4、1 个子步。|dt 1 s, 8 solver iterations, 1 CCD substep, 2 = Yoshida4, 1 substep.⟧ */
    struct CosmosWorld *world = cosmos_world_create(1.0, 8, 1, 2, 1, 0.0);
    if (world == NULL) { fprintf(stderr, "cosmos world\n"); return 1; }

    /* ⟦3 = 原点处的地球；4 阶球谐。|3 = Earth at the origin; degree 4 spherical harmonics.⟧ */
    if (!cosmos_world_set_central_body(world, 3)) { cosmos_world_destroy(world); return 1; }
    if (cosmos_world_add_celestial(world, 3, 4) < 0) { cosmos_world_destroy(world); return 1; }

    /* ⟦1 t 在 7,000 km 圆轨道（约 7.546 km/s），半径 1 m。|1 t in a 7,000 km circular orbit (~7.546 km/s), radius 1 m.⟧ */
    uint64_t satellite = cosmos_world_insert_body(world,
        cosmos_satellite_builder(1000.0, 7.0e6, 0.0, 0.0, 0.0, 7.546e3, 0.0, 1.0));
    if (satellite == 0) { cosmos_world_destroy(world); return 1; }

    for (int i = 0; i < 5827; i++) {                  /* ⟦约一圈轨道|about one orbit⟧ */
        int32_t r = cosmos_world_step(world, 1.0);    /* ⟦>0 推进的毫秒数；<0 跳过|>0 advanced ms; <0 skipped⟧ */
        if (r < 0) { fprintf(stderr, "step %d skipped (%d)\n", i, r); break; }
    }

    struct Vec3 p;
    if (cosmos_body_translation_out(world, satellite, &p) != 1) {
        cosmos_world_destroy(world);
        return 1;
    }
    printf("satellite %.1f %.1f %.1f m\n", p.x, p.y, p.z);

    const char *path = "/var/tmp/mission.mps";       /* ⟦必须是绝对路径|must be absolute⟧ */
    uint32_t rc = cosmos_world_save(world, (const uint8_t *)path, (uint32_t)strlen(path));
    if (rc != 0) printf("save refused: %u\n", rc);

    cosmos_world_destroy(world);
    return 0;
}"##;

// Java 22 FFM: the same symbols looked up at run time, no MPSNative class.
const EX_S3_C1_FFM: &str = r##"package org.polaris2023.mps;

import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.charset.StandardCharsets;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

/** ⟦无绑定层的一圈轨道：每个 cosmos 入口都按其 C 符号名查找。|One orbit with no binding layer: every cosmos entry by its C symbol name.⟧ */
public final class SatelliteFfm {
    private static final Linker LINKER = Linker.nativeLinker();

    private static MethodHandle fn(SymbolLookup lib, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(), fd);
    }

    public static void main(String[] args) throws Throwable {
        try (Arena arena = Arena.ofConfined()) {
            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(args[0]), arena);

            // ⟦先探测：struct Bool 是一个字节，因此其答案以一个字节到达。|Probe first: struct Bool is one byte, so its answer arrives as a byte.⟧
            MethodHandle supports = fn(lib, "abi_supports_ffm", FunctionDescriptor.of(JAVA_BYTE));
            if ((byte) supports.invokeExact() != 1)
                throw new IllegalStateException("cdylib reports no FFM surface");

            MethodHandle worldCreate = fn(lib, "cosmos_world_create",
                    FunctionDescriptor.of(ADDRESS, JAVA_DOUBLE, JAVA_INT, JAVA_INT,
                            JAVA_INT, JAVA_INT, JAVA_DOUBLE));
            MethodHandle setCentral = fn(lib, "cosmos_world_set_central_body",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT));
            MethodHandle addCelestial = fn(lib, "cosmos_world_add_celestial",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, JAVA_INT));
            MethodHandle satelliteBuilder = fn(lib, "cosmos_satellite_builder",
                    FunctionDescriptor.of(ADDRESS, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE));
            MethodHandle insertBody = fn(lib, "cosmos_world_insert_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle step = fn(lib, "cosmos_world_step",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_DOUBLE));
            MethodHandle translationOut = fn(lib, "cosmos_body_translation_out",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG, ADDRESS));
            MethodHandle save = fn(lib, "cosmos_world_save",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, ADDRESS, JAVA_INT));
            MethodHandle destroy = fn(lib, "cosmos_world_destroy",
                    FunctionDescriptor.ofVoid(ADDRESS));

            MemorySegment world = (MemorySegment) worldCreate.invokeExact(1.0, 8, 1, 2, 1, 0.0);
            if (world.address() == 0) throw new IllegalStateException("cosmos world");

            if ((byte) setCentral.invokeExact(world, 3) == 0)
                throw new IllegalStateException("no Earth");
            if ((int) addCelestial.invokeExact(world, 3, 4) < 0)
                throw new IllegalStateException("no gravity field");

            long satellite = (long) insertBody.invokeExact(world,
                    (MemorySegment) satelliteBuilder.invokeExact(
                            1000.0, 7.0e6, 0.0, 0.0, 0.0, 7.546e3, 0.0, 1.0));
            if (satellite == 0L) throw new IllegalStateException("insert");

            MemorySegment p = arena.allocate(24);          // ⟦Vec3 = 3 个 f64|Vec3 = 3 x f64⟧
            for (int i = 0; i < 5827; i++) {
                int r = (int) step.invokeExact(world, 1.0);
                if (r < 0) { System.out.println("step " + i + " skipped (" + r + ")"); break; }
            }
            if ((int) translationOut.invokeExact(world, satellite, p) != 1)
                throw new IllegalStateException("translation");
            System.out.printf("satellite %.1f %.1f %.1f m%n",
                    p.get(JAVA_DOUBLE, 0), p.get(JAVA_DOUBLE, 8), p.get(JAVA_DOUBLE, 16));

            // ⟦C 入口接收字节和长度；Java 保留绝对路径规则。|The C entry takes bytes and a length; Java keeps the absolute-path rule.⟧
            byte[] bytes = "/var/tmp/mission.mps".getBytes(StandardCharsets.UTF_8);
            MemorySegment path = arena.allocateFrom(JAVA_BYTE, bytes);
            int rc = (int) save.invokeExact(world, path, bytes.length);
            if (rc != 0) System.out.println("save refused: " + rc);

            destroy.invokeExact(world);
        }
    }
}"##;

// One orbit from a Rust host: cosmos.h is the only contract, so the opaque
// handles, the by-value Vec3 and every entry are declared here.
const EX_S3_C1_RUST: &str = r##"// ⟦satellite.rs -- 从 Rust 宿主通过 C ABI 的一圈轨道。|satellite.rs -- one orbit through the C ABI from a Rust host.⟧

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Vec3 {
    x: f64,
    y: f64,
    z: f64,
}

// ⟦头文件中的 struct Bool 是一个字节；本程序不传它，但|struct Bool is one byte in the header; this program passes none, but the⟧
// ⟦布局被声明，使镜像保持完整。|layout is declared so the mirror stays complete.⟧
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
    fn cosmos_abi_version() -> u32;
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
    fn cosmos_world_step(world: *mut CosmosWorld, dt: f64) -> i32;
    fn cosmos_body_translation_out(
        world: *const CosmosWorld,
        body: u64,
        out: *mut Vec3,
    ) -> i32;
    fn cosmos_world_save(world: *const CosmosWorld, path: *const u8, path_len: u32) -> u32;
}

fn main() {
    unsafe {
        // ⟦头文件自带的版本入口：仅链接此 cdylib 的宿主会读取|The header's own version entry: a host linking just this cdylib reads⟧
        // ⟦它，然后才信任任何其他声明。|it before trusting any other declaration.⟧
        assert_eq!(cosmos_abi_version(), 8, "cosmos.h ABI changed");

        // ⟦dt 1 s、8 次求解迭代、1 个 CCD 子步、2 = Yoshida4、1 个子步。|dt 1 s, 8 solver iterations, 1 CCD substep, 2 = Yoshida4, 1 substep.⟧
        let world = cosmos_world_create(1.0, 8, 1, 2, 1, 0.0);
        assert!(!world.is_null(), "cosmos world");

        // ⟦3 = 原点处的地球；4 阶球谐。|3 = Earth at the origin; degree 4 spherical harmonics.⟧
        assert_ne!(cosmos_world_set_central_body(world, 3), 0, "no Earth");
        assert!(cosmos_world_add_celestial(world, 3, 4) >= 0, "no gravity field");

        // ⟦1 t 在 7,000 km 圆轨道（约 7.546 km/s），半径 1 m。|1 t in a 7,000 km circular orbit (~7.546 km/s), radius 1 m.⟧
        let satellite = cosmos_world_insert_body(
            world,
            cosmos_satellite_builder(1000.0, 7.0e6, 0.0, 0.0, 0.0, 7.546e3, 0.0, 1.0),
        );
        assert_ne!(satellite, 0, "insert");

        for step in 0..5827 {
            // ⟦>0 推进毫秒数；<0 跳过。|>0 advanced milliseconds; <0 skipped.⟧
            let r = cosmos_world_step(world, 1.0);
            if r < 0 {
                println!("step {step} skipped ({r})");
                break;
            }
        }

        let mut p = Vec3::default();
        assert_eq!(cosmos_body_translation_out(world, satellite, &mut p), 1);
        println!("satellite {:.1} {:.1} {:.1} m", p.x, p.y, p.z);

        // ⟦C 入口接收字节加长度；绝对路径规则不变。|The C entry takes bytes plus a length; the absolute-path rule stays.⟧
        let path = "/var/tmp/mission.mps".as_bytes();
        let rc = cosmos_world_save(world, path.as_ptr(), path.len() as u32);
        if rc != 0 {
            println!("save refused: {rc}");
        }

        cosmos_world_destroy(world);
    }
}"##;

/// Satellite orbit — a focused tutorial split out of the old examples chapter.
pub fn SatelliteTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-satellite", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("tut-sat-tag") } }
                h1 { class: "page-title", { t!("tut-sat-title") } }
                p { class: "page-desc", { t!("tut-sat-desc") } }
            }
            div { class: "page-index", "T·24" }
        }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ex-s3-title") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(EX_S3_C1_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(EX_S3_C1) } } }
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(EX_S3_C1_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(EX_S3_C1_RUST) } } }
                }
                p { class: "p-muted", { t!("ex-s3-p2") } }
            }

        }
    }
}
