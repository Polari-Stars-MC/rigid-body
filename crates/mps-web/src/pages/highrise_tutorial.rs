//! 10,000 human-shaped rigid capsules around a 300 m tower: a contact-heavy
//! rigid-body scene, its thread scan and its animation.

use dioxus::prelude::*;
use dioxus_i18n::t;

const HR_S1_RS: &str = r##"use mps_core::rapier::collider::{
    collider_builder_build, collider_builder_create, collider_builder_create_halfspace,
    collider_builder_destroy, collider_builder_set_friction, collider_builder_set_restitution,
    world_insert_collider,
};
use mps_core::rapier::collision_mode::world_insert_default_collider;
use mps_core::rapier::ffi::{BodyStatus, Bool, Vec3};
use mps_core::rapier::rigid_body::{
    rigid_body_builder_build, rigid_body_builder_create, rigid_body_builder_set_additional_mass,
    rigid_body_builder_set_can_sleep, rigid_body_builder_set_linvel,
    rigid_body_builder_set_translation, world_insert_rigid_body,
};
use mps_core::rapier::world::{world_create, world_step};

const FLOORS: usize = 100;
const PER_SIDE: usize = 25;
const TOWER_HALF: f64 = 10.0;
const TOWER_HEIGHT: f64 = 300.0;
const CAPSULE_HALF_HEIGHT: f64 = 0.65;
const CAPSULE_RADIUS: f64 = 0.225;

let world = world_create(Vec3 {
    x: 0.0,
    y: -9.81,
    z: 0.0,
});
// ⟦地面：y = 0 的半空间，法线向上|Ground: half-space at y = 0 with an upward normal.⟧
let ground = collider_builder_create_halfspace(Vec3 {
    x: 0.0,
    y: 1.0,
    z: 0.0,
});
collider_builder_set_friction(ground, 0.6);
let _ = world_insert_collider(world, collider_builder_build(ground));

// ⟦塔楼：固定在 150 m 高处的 20×300×20 m 长方体|Tower: a fixed 20 x 300 x 20 m cuboid centred at 150 m.⟧
let tower_body_builder = rigid_body_builder_create(BodyStatus::Fixed as u32);
rigid_body_builder_set_translation(
    tower_body_builder,
    Vec3 {
        x: 0.0,
        y: TOWER_HEIGHT * 0.5,
        z: 0.0,
    },
);
let tower_body = world_insert_rigid_body(world, rigid_body_builder_build(tower_body_builder));
let tower_collider = collider_builder_create(
    1,
    Vec3 {
        x: TOWER_HALF,
        y: TOWER_HEIGHT * 0.5,
        z: TOWER_HALF,
    },
);
collider_builder_set_friction(tower_collider, 0.7);
let _ = world_insert_default_collider(world, tower_body, tower_collider, std::ptr::null());
collider_builder_destroy(tower_collider);

// ⟦共享的胶囊构建器：0.65 m 半段 + 0.225 m 半径 = 1.75 m 高|One shared capsule builder: 0.65 m half segment plus 0.225 m radius = 1.75 m tall.⟧
let person_collider = collider_builder_create(
    2,
    Vec3 {
        x: CAPSULE_HALF_HEIGHT,
        y: CAPSULE_RADIUS,
        z: 0.0,
    },
);
collider_builder_set_friction(person_collider, 0.45);
collider_builder_set_restitution(person_collider, 0.05);
for floor in 0..FLOORS {
    for side in 0..4 {
        for slot in 0..PER_SIDE {
            let along = (slot as f64 - 12.0) * 0.8;
            let y = 2.0 + floor as f64 * 3.0;
            let offset = TOWER_HALF + CAPSULE_RADIUS + 0.125;
            let (position, velocity) = match side {
                0 => (
                    Vec3 {
                        x: -offset,
                        y,
                        z: along,
                    },
                    Vec3 {
                        x: -3.0,
                        y: 0.0,
                        z: 0.0,
                    },
                ),
                1 => (
                    Vec3 {
                        x: offset,
                        y,
                        z: along,
                    },
                    Vec3 {
                        x: 3.0,
                        y: 0.0,
                        z: 0.0,
                    },
                ),
                2 => (
                    Vec3 {
                        x: along,
                        y,
                        z: offset,
                    },
                    Vec3 {
                        x: 0.0,
                        y: 0.0,
                        z: 3.0,
                    },
                ),
                _ => (
                    Vec3 {
                        x: along,
                        y,
                        z: -offset,
                    },
                    Vec3 {
                        x: 0.0,
                        y: 0.0,
                        z: -3.0,
                    },
                ),
            };
            let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
            rigid_body_builder_set_additional_mass(builder, 70.0);
            rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
            rigid_body_builder_set_translation(builder, position);
            rigid_body_builder_set_linvel(builder, velocity);
            let handle = world_insert_rigid_body(world, rigid_body_builder_build(builder));
            world_insert_default_collider(world, handle, person_collider, std::ptr::null());
        }
    }
}
collider_builder_destroy(person_collider);

// ⟦540 步 = 9 s；顶层从 299 m 落到地面约 7.8 s|540 steps = 9 s; the top floor falls from 299 m in about 7.8 s.⟧
for _ in 0..540 {
    world_step(world, 1.0 / 60.0);
}"##;

/// The high-rise falling-capsule scenario, its thread scan and its animation.
///
/// Prose lives in `i18n/locales/*.ftl` (`hr-*`); the example is
/// `crates/mps-test/examples/highrise_fall_bench.rs`.
pub fn HighriseTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-highrise", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("hri-tag") } }
                h1 { class: "page-title", { t!("hri-title") } }
                p { class: "page-desc", { t!("hri-desc") } }
            }
            div { class: "page-index", "T·59" }
        }

        div { class: "section-card",
            p { class: "p-lead", { t!("hri-intro") } }
            aside { class: "callout callout-warn", { t!("hri-intro-note") } }
        }

        // ── 1. The scene ───────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("hri-s1-title") } }
            p { { t!("hri-s1-p1") } }
            p { class: "p-muted", { t!("hri-s1-p2") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(HR_S1_RS) } } }
            }
            p { class: "p-muted", { t!("hri-s1-p3") } }
        }

        // ── 2. Threads ─────────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("hri-s2-title") } }
            p { { t!("hri-s2-p1") } }
            p { { t!("hri-s2-p2") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("hri-s2-t1-h1") } }
                        th { { t!("hri-s2-t1-h2") } }
                        th { { t!("hri-s2-t1-h3") } }
                        th { { t!("hri-s2-t1-h4") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("hri-s2-t1-r1c1") } }
                            td { { t!("hri-s2-t1-r1c2") } }
                            td { { t!("hri-s2-t1-r1c3") } }
                            td { { t!("hri-s2-t1-r1c4") } }
                        }
                        tr {
                            td { { t!("hri-s2-t1-r2c1") } }
                            td { { t!("hri-s2-t1-r2c2") } }
                            td { { t!("hri-s2-t1-r2c3") } }
                            td { { t!("hri-s2-t1-r2c4") } }
                        }
                        tr {
                            td { { t!("hri-s2-t1-r3c1") } }
                            td { { t!("hri-s2-t1-r3c2") } }
                            td { { t!("hri-s2-t1-r3c3") } }
                            td { { t!("hri-s2-t1-r3c4") } }
                        }
                        tr {
                            td { { t!("hri-s2-t1-r4c1") } }
                            td { { t!("hri-s2-t1-r4c2") } }
                            td { { t!("hri-s2-t1-r4c3") } }
                            td { { t!("hri-s2-t1-r4c4") } }
                        }
                        tr {
                            td { { t!("hri-s2-t1-r5c1") } }
                            td { { t!("hri-s2-t1-r5c2") } }
                            td { { t!("hri-s2-t1-r5c3") } }
                            td { { t!("hri-s2-t1-r5c4") } }
                        }
                    }
                }
            }
            p { class: "p-muted", { t!("hri-s2-p3") } }
        }

        // ── 3. CSV and animation ───────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("hri-s3-title") } }
            p { { t!("hri-s3-p1") } }
            p { class: "p-muted", { t!("hri-s3-p2") } }
        }

        // ── 4. Variations ──────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("hri-s4-title") } }
            p { { t!("hri-s4-p1") } }
            div { class: "callout-note",
                p { { t!("hri-s4-note") } }
            }
        }

        }
    }
}
