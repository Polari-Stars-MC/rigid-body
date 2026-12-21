//! Performance practice: the free-fall benchmark, the thread-count scan, the
//! million-body runs and the f64 Vulkan fluid path.

use dioxus::prelude::*;
use dioxus_i18n::t;

const PF_S1_RS: &str = r##"use std::time::Instant;

use mps_core::rapier::collider::{collider_builder_create, collider_builder_destroy};
use mps_core::rapier::collision_mode::world_insert_default_collider;
use mps_core::rapier::ffi::{BodyStatus, Bool, Vec3};
use mps_core::rapier::rigid_body::{
    rigid_body_builder_build, rigid_body_builder_create,
    rigid_body_builder_set_additional_mass, rigid_body_builder_set_can_sleep,
    rigid_body_builder_set_translation, rigid_body_get_linvel_out,
    rigid_body_get_translation_out, world_insert_rigid_body,
};
use mps_core::rapier::world::{world_create, world_destroy, world_step};

const COUNT: usize = 10_000;
const DT: f64 = 1.0 / 60.0;

// ⟦无地面、无接触、全部保持唤醒：先量出纯重力 + 刚体管线的成本|No ground, no contacts, everyone awake: measure the pure gravity plus rigid-body pipeline cost first.⟧
let world = world_create(Vec3 {
    x: 0.0,
    y: -9.81,
    z: 0.0,
});
let ball = collider_builder_create(0, Vec3 { x: 0.5, y: 0.0, z: 0.0 });
let mut handles = Vec::with_capacity(COUNT);
let start = Instant::now();
for index in 0..COUNT {
    // ⟦25×20×20 的 3 m 格点；格距大于球的直径，球之间永远不会接触|25 x 20 x 20 lattice at 3 m; the spacing exceeds the ball diameter, so balls never touch.⟧
    let ix = index / 400;
    let iy = (index % 400) / 20;
    let iz = index % 20;
    let position = Vec3 {
        x: (ix as f64 - 12.0) * 3.0,
        y: 1000.0 + iy as f64 * 3.0,
        z: (iz as f64 - 9.5) * 3.0,
    };
    let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    rigid_body_builder_set_additional_mass(builder, 1.0);
    rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
    rigid_body_builder_set_translation(builder, position);
    let handle = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    world_insert_default_collider(world, handle, ball, std::ptr::null());
    handles.push(handle);
}
collider_builder_destroy(ball);
let creation = start.elapsed();

// ⟦只计 world_step；创建、回读和打印都不在计时区间内|Time only world_step; creation, readback and printing stay outside the timer.⟧
let mut total = 0.0;
for _ in 0..600 {
    let step_start = Instant::now();
    world_step(world, DT);
    total += step_start.elapsed().as_secs_f64();
}
let mut pose = Vec3::default();
let mut vel = Vec3::default();
rigid_body_get_translation_out(world, handles[0], &mut pose);
rigid_body_get_linvel_out(world, handles[0], &mut vel);
println!(
    "creation {:.1} ms, step mean {:.1} ms, body0 vy {:.2} m/s",
    creation.as_secs_f64() * 1.0e3,
    total / 600.0 * 1.0e3,
    vel.y
);
world_destroy(world);"##;

const PF_S2_RS: &str = r##"use mps_core::rapier::parallel::{set_thread_count, thread_count};

// ⟦必须在第一次 world_step / fluid_step 之前调用；线程池已经启动后返回 false|Call before the first world_step / fluid_step; once the pool is running it returns false.⟧
let ok = set_thread_count(12);
println!("set_thread_count {ok}; now {} thread(s)", thread_count());

// ⟦环境变量是进程启动时的另一种写法；两者不要混用|The environment variable is the process-start alternative; do not mix the two.⟧"##;

const PF_S4_RS: &str = r##"use mps_core::rapier::ffi::{Bool, Vec3};
use mps_core::rapier::fluid_sph::{fluid_add_particle, fluid_create, fluid_step};
use mps_core::rapier::particle_pipeline::{
    fluid_get_backend, fluid_get_gpu_details, fluid_set_gpu_adapter_policy, fluid_set_gpu_mode,
    fluid_set_gpu_threshold, FluidBackendReport, FluidGpuDetails, MPS_FLUID_GPU_MODE_AUTO,
};
use mps_core::rapier::world::{world_create, world_destroy};

let world = world_create(Vec3::default());
let id = fluid_create(world, 0.0, 0.0, 0.0, 0.5, 2000.0, 1000.0, 0.05, 0.0);
// ⟦立方晶格：每边 8 个粒子，间距 0.25 m；正式基准用 16 到 100|Cubic lattice: 8 particles per side at 0.25 m; the benchmark uses sides 16 to 100.⟧
for x in 0..8 {
    for y in 0..8 {
        for z in 0..8 {
            fluid_add_particle(
                world,
                id,
                x as f64 * 0.25,
                y as f64 * 0.25,
                z as f64 * 0.25,
                0.0,
                0.0,
                0.0,
                1.0,
            );
        }
    }
}

// ⟦适配器策略：不允许软件设备、拒绝虚拟 GPU、忽略保留的 f32 标志|Adapter policy: no software device, reject virtual GPUs, ignore the reserved f32 flag.⟧
fluid_set_gpu_adapter_policy(world, id, Bool::FALSE, Bool::TRUE, Bool::FALSE);
fluid_set_gpu_threshold(world, id, 0);
fluid_set_gpu_mode(world, id, MPS_FLUID_GPU_MODE_AUTO);
fluid_step(world, id, 1.0 / 60.0);

let mut report = FluidBackendReport::default();
let _ = fluid_get_backend(world, id, &mut report);
let mut details = FluidGpuDetails::default();
if report.gpu == Bool::TRUE && fluid_get_gpu_details(world, id, &mut details) == Bool::TRUE {
    println!(
        "api {} vendor 0x{:04x} precision {} workgroup {}",
        details.api, details.vendor, details.precision, details.workgroup_size
    );
} else {
    println!("CPU fallback reason {}", report.cpu_reason);
}
world_destroy(world);"##;

/// Practical performance chapter for the rigid-body free-fall benchmarks, the
/// thread-count scan, the million-body runs and the Vulkan fluid path.
///
/// Prose lives in `i18n/locales/*.ftl` (`pf-*`); the examples are
/// `crates/mps-test/examples/free_fall_bench.rs` and `gpu_bench.rs`.
pub fn PerformanceTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-performance", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("pf-tag") } }
                h1 { class: "page-title", { t!("pf-title") } }
                p { class: "page-desc", { t!("pf-desc") } }
            }
            div { class: "page-index", "T·58" }
        }

        div { class: "section-card",
            p { class: "p-lead", { t!("pf-intro") } }
            aside { class: "callout callout-warn", { t!("pf-intro-note") } }
        }

        // ── 1. The 10,000-body free-fall harness ───────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("pf-s1-title") } }
            p { { t!("pf-s1-p1") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(PF_S1_RS) } } }
            }
            p { class: "p-muted", { t!("pf-s1-p2") } }
            div { class: "callout-note",
                p { { t!("pf-s1-note") } }
            }
        }

        // ── 2. Threads ─────────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("pf-s2-title") } }
            p { { t!("pf-s2-p1") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(PF_S2_RS) } } }
            }
            p { { t!("pf-s2-p2") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("pf-s2-t1-h1") } }
                        th { { t!("pf-s2-t1-h2") } }
                        th { { t!("pf-s2-t1-h3") } }
                        th { { t!("pf-s2-t1-h4") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("pf-s2-t1-r1c1") } }
                            td { { t!("pf-s2-t1-r1c2") } }
                            td { { t!("pf-s2-t1-r1c3") } }
                            td { { t!("pf-s2-t1-r1c4") } }
                        }
                        tr {
                            td { { t!("pf-s2-t1-r2c1") } }
                            td { { t!("pf-s2-t1-r2c2") } }
                            td { { t!("pf-s2-t1-r2c3") } }
                            td { { t!("pf-s2-t1-r2c4") } }
                        }
                        tr {
                            td { { t!("pf-s2-t1-r3c1") } }
                            td { { t!("pf-s2-t1-r3c2") } }
                            td { { t!("pf-s2-t1-r3c3") } }
                            td { { t!("pf-s2-t1-r3c4") } }
                        }
                        tr {
                            td { { t!("pf-s2-t1-r4c1") } }
                            td { { t!("pf-s2-t1-r4c2") } }
                            td { { t!("pf-s2-t1-r4c3") } }
                            td { { t!("pf-s2-t1-r4c4") } }
                        }
                        tr {
                            td { { t!("pf-s2-t1-r5c1") } }
                            td { { t!("pf-s2-t1-r5c2") } }
                            td { { t!("pf-s2-t1-r5c3") } }
                            td { { t!("pf-s2-t1-r5c4") } }
                        }
                    }
                }
            }
            p { class: "p-muted", { t!("pf-s2-p3") } }
        }

        // ── 3. Million and ten million bodies ──────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("pf-s3-title") } }
            p { { t!("pf-s3-p1") } }
            p { class: "p-muted", { t!("pf-s3-p2") } }
            p { { t!("pf-s3-p3") } }
        }

        // ── 4. The GPU fluid path ──────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("pf-s4-title") } }
            p { { t!("pf-s4-p1") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(PF_S4_RS) } } }
            }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("pf-s4-t1-h1") } }
                        th { { t!("pf-s4-t1-h2") } }
                        th { { t!("pf-s4-t1-h3") } }
                        th { { t!("pf-s4-t1-h4") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("pf-s4-t1-r1c1") } }
                            td { { t!("pf-s4-t1-r1c2") } }
                            td { { t!("pf-s4-t1-r1c3") } }
                            td { { t!("pf-s4-t1-r1c4") } }
                        }
                        tr {
                            td { { t!("pf-s4-t1-r2c1") } }
                            td { { t!("pf-s4-t1-r2c2") } }
                            td { { t!("pf-s4-t1-r2c3") } }
                            td { { t!("pf-s4-t1-r2c4") } }
                        }
                        tr {
                            td { { t!("pf-s4-t1-r3c1") } }
                            td { { t!("pf-s4-t1-r3c2") } }
                            td { { t!("pf-s4-t1-r3c3") } }
                            td { { t!("pf-s4-t1-r3c4") } }
                        }
                        tr {
                            td { { t!("pf-s4-t1-r4c1") } }
                            td { { t!("pf-s4-t1-r4c2") } }
                            td { { t!("pf-s4-t1-r4c3") } }
                            td { { t!("pf-s4-t1-r4c4") } }
                        }
                        tr {
                            td { { t!("pf-s4-t1-r5c1") } }
                            td { { t!("pf-s4-t1-r5c2") } }
                            td { { t!("pf-s4-t1-r5c3") } }
                            td { { t!("pf-s4-t1-r5c4") } }
                        }
                    }
                }
            }
            p { class: "p-muted", { t!("pf-s4-p2") } }
        }

        // ── 5. Checklist ───────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("pf-s5-title") } }
            p { { t!("pf-s5-p1") } }
            p { class: "p-muted", { t!("pf-s5-p2") } }
        }

        }
    }
}
