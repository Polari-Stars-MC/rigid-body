use dioxus::prelude::*;
use dioxus_i18n::t;

const EX_S4_C2: &str = r##"use mps_formula::celestial_data::EARTH_GM;
use mps_formula::spaceflight::{kepler_period, plane_change_delta_v};

let (r_leo, r_geo) = (6_778_137.0, 42_164_000.0);          // ⟦400 km 近地轨道 / 地球同步轨道，单位：米|400 km LEO / GEO, metres⟧

let period = kepler_period(EARTH_GM, r_leo).expect("r > 0");
let v_leo = (EARTH_GM / r_leo).sqrt();
let dv_plane = plane_change_delta_v(v_leo, 28.5_f64.to_radians()).unwrap();

println!("LEO period {:.1} min, 28.5 deg plane change {:.0} m/s", period / 60.0, dv_plane);"##;

const EX_S4_C2_JNI: &str = r##"import static org.polaris2023.mps.MPSNative.*;

System.load(args[0]);                               // ⟦libmps / mps.dll / libmps.dylib|libmps / mps.dll / libmps.dylib⟧

// ⟦mps_formula::EARTH_GM 是 Rust 常量，不是 C 导出，因此在这里重新声明。|mps_formula::EARTH_GM is a Rust constant, not a C export, so it is restated.⟧
final double EARTH_GM = 3.986004415e14;             // ⟦m^3/s^2|m^3/s^2⟧
final double R_LEO = 6_778_137.0;                   // ⟦400 km 近地轨道，单位：米|400 km LEO, metres⟧

double period = spaceKeplerPeriod(EARTH_GM, R_LEO);
double vLeo = Math.sqrt(EARTH_GM / R_LEO);
// ⟦plane_change_delta_v 没有 JNI 绑定：MPSNative 没有这个方法，因此|no JNI binding for plane_change_delta_v: MPSNative has no such method, so the⟧
// ⟦平面变更公式在这里重新写出（2 v sin(di / 2)）。|plane-change formula is repeated here (2 v sin(di / 2)).⟧
double dvPlane = 2.0 * vLeo * Math.sin(Math.toRadians(28.5) / 2.0);

System.out.printf("LEO period %.1f min, 28.5 deg plane change %.0f m/s%n",
        period / 60.0, dvPlane);"##;

const EX_S4_C2_FFM: &str = r##"import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);
Linker linker = Linker.nativeLinker();

try (Arena arena = Arena.ofConfined()) {
    // ⟦mps-ffm 静态链接了公式层，因此同一个库同时提供|mps-ffm statically links the formula layer, so one library answers both⟧
    // ⟦探测入口和航天飞行入口。|the probe and the spaceflight entry.⟧
    SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(args[0]), arena);
    MethodHandle supportsFfm = linker.downcallHandle(
            lib.find("abi_supports_ffm").orElseThrow(), FunctionDescriptor.of(BOOL));
    if (((MemorySegment) supportsFfm.invokeExact((SegmentAllocator) arena)).get(JAVA_BYTE, 0L) == 0) {
        throw new IllegalStateException("cdylib reports no FFM surface");
    }

    MethodHandle keplerPeriod = linker.downcallHandle(
            lib.find("space_kepler_period").orElseThrow(),
            FunctionDescriptor.of(C_DOUBLE, C_DOUBLE, C_DOUBLE));

    final double EARTH_GM = 3.986004415e14;         // ⟦mps_formula::EARTH_GM，m^3/s^2|mps_formula::EARTH_GM, m^3/s^2⟧
    final double R_LEO = 6_778_137.0;               // ⟦400 km 近地轨道，单位：米|400 km LEO, metres⟧

    double period = (double) keplerPeriod.invokeExact(EARTH_GM, R_LEO);
    double vLeo = Math.sqrt(EARTH_GM / R_LEO);
    // ⟦plane_change_delta_v 没有 FFM 绑定：头文件没有平面变更|no FFM binding for plane_change_delta_v: the header has no plane-change⟧
    // ⟦入口，因此公式留在宿主机侧。|entry, so the formula stays host-side.⟧
    double dvPlane = 2.0 * vLeo * Math.sin(Math.toRadians(28.5) / 2.0);

    System.out.printf("LEO period %.1f min, 28.5 deg plane change %.0f m/s%n",
            period / 60.0, dvPlane);
}"##;

const EX_S4_C2_C: &str = r##"#include <math.h>
#include <stdio.h>

#include "rigid_body.h"

int main(void) {
    /* ⟦mps_formula::EARTH_GM 是 Rust 常量，不是 C 导出，因此|mps_formula::EARTH_GM is a Rust constant, not a C export, so it is⟧
       ⟦重新声明；space_kepler_period 是头文件所|restated; space_kepler_period is the one formula entry the header does⟧
       ⟦携带的唯一公式入口。|carry.⟧ */
    const double EARTH_GM = 3.986004415e14;             /* ⟦m^3/s^2|m^3/s^2⟧ */
    const double R_LEO = 6778137.0;                     /* ⟦400 km 近地轨道，单位：米|400 km LEO, metres⟧ */

    double period = space_kepler_period(EARTH_GM, R_LEO);
    double v_leo = sqrt(EARTH_GM / R_LEO);
    /* ⟦rigid_body.h 没有平面变更入口，因此宿主机重复这个公式|rigid_body.h has no plane-change entry, so the host repeats the formula⟧
       ⟦（2 v sin(di / 2)）；28.5 deg 转为弧度后取半。|(2 v sin(di / 2)); 28.5 deg in radians, halved.⟧ */
    double dv_plane = 2.0 * v_leo * sin(0.5 * 28.5 * 3.141592653589793 / 180.0);

    printf("LEO period %.1f min, 28.5 deg plane change %.0f m/s\n",
           period / 60.0, dv_plane);
    return 0;
}"##;

/// Formulas offline — a focused tutorial split out of the old examples chapter.
pub fn FormulaTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-formula", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("tut-form-tag") } }
                h1 { class: "page-title", { t!("tut-form-title") } }
                p { class: "page-desc", { t!("tut-form-desc") } }
            }
            div { class: "page-index", "T·3" }
        }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ex-s4-title") } }
                p { class: "p-lead", { t!("ex-s4-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(EX_S4_C2_C) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(EX_S4_C2) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(EX_S4_C2_JNI) } } }
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(EX_S4_C2_FFM) } } }
                }
                p { class: "p-muted", { t!("ex-s4-p3") } }
            }

        }
    }
}
