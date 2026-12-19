use dioxus::prelude::*;
use dioxus_i18n::t;

const EX_S10_C1: &str = r##"// A fracturable body: one cuboid cut by Voronoi seeds
MemorySegment seeds = arena.allocate(24L * seedCount);            // array of Vec3
MemorySegment material = arena.allocate(40);                      // FractureMaterial
material.set(ValueLayout.JAVA_DOUBLE, 0, 50e9);                   // youngs_modulus
material.set(ValueLayout.JAVA_DOUBLE, 8, 0.25);                   // poisson_ratio
material.set(ValueLayout.JAVA_DOUBLE, 16, 1.2e6);                 // fracture_toughness
material.set(ValueLayout.JAVA_DOUBLE, 24, 120.0);                 // surface_energy
material.set(ValueLayout.JAVA_DOUBLE, 32, 2500.0);                // density

long glass = fractureMeshBodyCreateWithVoronoi(world,
        1 /* Cuboid */, 0.5, 1.0, 0.02, 0, 0, 5, 0,                 // a pane of glass
        -0.5, -1.0, -0.02, 0.5, 1.0, 0.02,                          // fracture bounds
        seeds.address(), seedCount,
        material.address(),
        1 /* connect_fragments */, 0.0 /* edge_shrink */);

fractureMeshBodySetTrigger(world, (int) glass, 1 /* stress intensity */, 1.0e6);

// after each step: whatever got hit hard enough breaks itself, returns the ids
int broken = worldAutoFractureFromContactForces(world, 1.0, idsBuffer.address(), 64);"##;
const EX_S11_C1: &str = r##"byte[] chunk = new byte[16 * 16 * 16];     // 0 = empty, non-zero = solid
long cb = colliderBuilderCreateVoxelBytes(chunk,
        16, 16, 16,                        // grid size on each axis
        0.5, 0.5, 0.5,                     // cell size (m)
        ox, oy, oz,                        // chunk origin
        0 /* mode */, 0 /* dynamic_body */, 0, 0);
long ground = worldInsertCollider(world, colliderBuilderBuild(cb));   // static: no parent body"##;

/// Fracture and voxels — a focused tutorial split out of the old examples chapter.
pub fn FractureVoxelTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-fracture-voxel", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("tut-fv-tag") } }
                h1 { class: "page-title", { t!("tut-fv-title") } }
                p { class: "page-desc", { t!("tut-fv-desc") } }
            }
            div { class: "page-index", "T·7" }
        }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ex-s10-title") } }
                div { class: "code-block",
                    pre { code { { EX_S10_C1 } } }
                }
                p { class: "p-muted", { t!("ex-s10-p2") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ex-s11-title") } }
                div { class: "code-block",
                    pre { code { { EX_S11_C1 } } }
                }
                p { class: "p-muted", { t!("ex-s11-p2") } }
            }

        }
    }
}
