use dioxus::prelude::*;
use dioxus_i18n::t;

/// Box3D batch colliders -- batch insertion + merging + physics-feel presets.
pub fn Batch() -> Element {
    rsx! {
        section { id: "sec-batch", class: "doc-section",
        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("batch-tag") } }
                h1 { class: "page-title", { t!("batch-title") } }
                p { class: "page-desc", { t!("batch-desc") } }
            }
            div { class: "page-index", "13" }
        }

        // -- pipeline overview ------------------------------------------------
        div { class: "section-card",
            h2 { { t!("batch-pipeline-title") } }
            p { class: "p-lead", { t!("batch-pipeline-lead") } }
            div { class: "step-row",
                div { class: "step-circle", "1" }
                div { class: "step-body",
                    h3 { { t!("batch-step-1-title") } }
                    p { { t!("batch-step-1-desc") } }
                }
            }
            div { class: "step-row",
                div { class: "step-circle", "2" }
                div { class: "step-body",
                    h3 { { t!("batch-step-2-title") } }
                    p { { t!("batch-step-2-desc") } }
                }
            }
            div { class: "step-row",
                div { class: "step-circle", "3" }
                div { class: "step-body",
                    h3 { { t!("batch-step-3-title") } }
                    p { { t!("batch-step-3-desc") } }
                }
            }
            div { class: "step-row",
                div { class: "step-circle", "4" }
                div { class: "step-body",
                    h3 { { t!("batch-step-4-title") } }
                    p { { t!("batch-step-4-desc") } }
                }
            }
        }

        // -- ColliderRequest fields ------------------------------------------
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("batch-request-title") } }
            p { class: "p-muted", { t!("batch-request-lead") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("batch-col-field") } }
                        th { { t!("batch-col-type") } }
                        th { { t!("batch-col-desc") } }
                    } }
                    tbody {
                        tr {
                            td { "shape" }
                            td { "ShapeDesc" }
                            td { { t!("batch-field-shape") } }
                        }
                        tr {
                            td { "translation" }
                            td { "Vec3" }
                            td { { t!("batch-field-translation") } }
                        }
                        tr {
                            td { "rotation" }
                            td { "Quat" }
                            td { { t!("batch-field-rotation") } }
                        }
                        tr {
                            td { "friction" }
                            td { "f64" }
                            td { { t!("batch-field-friction") } }
                        }
                        tr {
                            td { "restitution" }
                            td { "f64" }
                            td { { t!("batch-field-restitution") } }
                        }
                        tr {
                            td { "density" }
                            td { "f64" }
                            td { { t!("batch-field-density") } }
                        }
                        tr {
                            td { "collision_groups" }
                            td { "InteractionGroupsDesc" }
                            td { { t!("batch-field-collision-groups") } }
                        }
                        tr {
                            td { "solver_groups" }
                            td { "InteractionGroupsDesc" }
                            td { { t!("batch-field-solver-groups") } }
                        }
                        tr {
                            td { "body_parent" }
                            td { "RigidBodyHandleRaw" }
                            td { { t!("batch-field-body-parent") } }
                        }
                        tr {
                            td { "is_sensor" }
                            td { "Bool" }
                            td { { t!("batch-field-is-sensor") } }
                        }
                        tr {
                            td { "active_events" }
                            td { "u32" }
                            td { { t!("batch-field-active-events") } }
                        }
                        tr {
                            td { "active_hooks" }
                            td { "u32" }
                            td { { t!("batch-field-active-hooks") } }
                        }
                        tr {
                            td { "erosion_margin" }
                            td { "f64" }
                            td { { t!("batch-field-erosion-margin") } }
                        }
                    }
                }
            }
        }

        // -- Box3D presets ---------------------------------------------------
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("batch-preset-title") } }
            p { class: "p-lead", { t!("batch-preset-lead") } }
            div { class: "feature-grid",
                div { class: "feature-card",
                    h3 { { t!("batch-preset-default-title") } }
                    p { { t!("batch-preset-default-desc") } }
                    div { class: "code-block",
                        pre { code {
                            { crate::code_loc::loc("friction=0.6  restitution=0.2\ndensity=1.0  erosion=0.01\ndamping=0.05  ccd=1  solver=4") }
                        } }
                    }
                }
                div { class: "feature-card",
                    h3 { { t!("batch-preset-sticky-title") } }
                    p { { t!("batch-preset-sticky-desc") } }
                    div { class: "code-block",
                        pre { code {
                            { crate::code_loc::loc("friction=0.9  restitution=0.0\ndensity=1.0  erosion=0.01\ndamping=0.05  ccd=1  solver=4") }
                        } }
                    }
                }
                div { class: "feature-card",
                    h3 { { t!("batch-preset-bouncy-title") } }
                    p { { t!("batch-preset-bouncy-desc") } }
                    div { class: "code-block",
                        pre { code {
                            { crate::code_loc::loc("friction=0.2  restitution=0.7\ndensity=0.8  erosion=0.005\ndamping=0.02  ccd=2  solver=8") }
                        } }
                    }
                }
            }
        }

        // -- merge strategy --------------------------------------------------
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("batch-merge-title") } }
            p { class: "p-lead", { t!("batch-merge-lead") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("batch-col-scenario") } }
                        th { { t!("batch-col-result") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("batch-merge-same-material") } }
                            td { { t!("batch-merge-compound") } }
                        }
                        tr {
                            td { { t!("batch-merge-diff-material") } }
                            td { { t!("batch-merge-separate") } }
                        }
                        tr {
                            td { { t!("batch-merge-dynamic-parent") } }
                            td { { t!("batch-merge-attach") } }
                        }
                        tr {
                            td { { t!("batch-merge-sensor") } }
                            td { { t!("batch-merge-sensor-result") } }
                        }
                    }
                }
            }
        }

        // -- erosion ---------------------------------------------------------
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("batch-erosion-title") } }
            p { class: "p-lead", { t!("batch-erosion-lead") } }
            div { class: "feature-grid",
                div { class: "feature-card",
                    h3 { "Cuboid → RoundCuboid" }
                    p { { t!("batch-erosion-cuboid") } }
                }
                div { class: "feature-card",
                    h3 { "Cylinder → RoundCylinder" }
                    p { { t!("batch-erosion-cylinder") } }
                }
                div { class: "feature-card",
                    h3 { "Cone → RoundCone" }
                    p { { t!("batch-erosion-cone") } }
                }
            }
            p { class: "p-note", { t!("batch-erosion-note") } }
        }

        // -- FFI entry points ------------------------------------------------
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("batch-ffi-title") } }
            p { class: "p-muted", { t!("batch-ffi-lead") } }
            div { class: "code-block",
                pre { code {
                    { crate::code_loc::loc("// ⟦批量插入碰撞体|batch-insert colliders⟧\nuint32_t world_batch_add_colliders(\n    struct WorldHandle *world,\n    const struct ColliderRequest *requests,\n    uint32_t count,\n    struct Box3DPreset preset,\n    ColliderHandleRaw *out_handles,\n    uint32_t out_capacity);\n\n// ⟦将静态形状合并为单个复合体|merge static shapes into a single compound⟧\nuint32_t world_merge_static_shapes(\n    struct WorldHandle *world,\n    const struct ColliderRequest *requests,\n    uint32_t count,\n    struct Box3DPreset preset,\n    ColliderHandleRaw *out_handles,\n    uint32_t out_capacity);\n\n// ⟦预设构造函数|preset constructors⟧\nstruct Box3DPreset box3d_preset_default(void);\nstruct Box3DPreset box3d_preset_sticky(void);\nstruct Box3DPreset box3d_preset_bouncy(void);") }
                } }
            }
        }

        // -- limits ----------------------------------------------------------
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("batch-limits-title") } }
            ul { class: "ul-plain",
                li { { t!("batch-limit-max-requests") } }
                li { { t!("batch-limit-max-compound") } }
                li { { t!("batch-limit-erosion-zero") } }
            }
        }

        // -- usage example ---------------------------------------------------
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("batch-example-title") } }
            p { class: "p-muted", { t!("batch-example-lead") } }
            div { class: "code-block",
                pre { code {
                    { crate::code_loc::loc(r#"// ⟦C 侧：构建 3 个球体请求（shape_type 0 = ball，a = radius）|C side: build 3 sphere requests (shape_type 0 = ball, a = radius)⟧
ColliderRequest requests[3] = {{ 0 }};
for (int i = 0; i < 3; ++i) {{
    requests[i].shape.shape_type = 0;
    requests[i].shape.a = 0.5;
}}

Box3DPreset preset = box3d_preset_default();
ColliderHandleRaw handles[3];
uint32_t n = world_batch_add_colliders(
    world, requests, 3, preset, handles, 3);
// ⟦相同材质 -> 合并为 1 个复合体（3 个球体）|same material -> merged into 1 compound (3 spheres)⟧"#) }
                } }
            }
        }

        }
    }
}
