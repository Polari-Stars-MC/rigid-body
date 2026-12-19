use dioxus::prelude::*;
use dioxus_i18n::t;

// The code stays in module-level constants, not in `rsx!` string literals: a
// literal inside `rsx!` is parsed as a format string, so a brace in C would
// start an interpolation. Interpolating the constant as an expression renders
// the text verbatim.

const SCENE_REQUEST_C: &str = r##"// A static box is one ColliderRequest. No builder, no per-shape insert.
#define COLS 20
#define ROWS 20
#define STATIC_COUNT (COLS * ROWS + 2)

static struct InteractionGroupsDesc pair(unsigned memberships, unsigned filter) {
    struct InteractionGroupsDesc g = { memberships, filter };
    return g;
}

static void cuboid_request(struct ColliderRequest *r, double x, double y, double z,
                           double hx, double hy, double hz, double tilt_x) {
    r->shape.shape_type = 1;                  // ShapeType: 1 = Cuboid
    r->shape.a = hx;                          // half extents, all three must be > 0
    r->shape.b = hy;
    r->shape.c = hz;
    r->translation = (struct Vec3){ x, y, z };
    r->rotation = (struct Quat){ sin(0.5 * tilt_x), 0.0, 0.0, cos(0.5 * tilt_x) };
    r->friction = 0.9;                        // identical on every part: one merge key
    r->density = 1.0;                         // ignored: parentless shapes are static
    r->collision_groups = pair(0x1u, 0x1u);   // never leave these at zero, see the pitfall
    r->solver_groups = pair(0x1u, 0x1u);
    r->erosion_margin = 0.0;                  // 0 means: take the preset's margin
}

static ColliderHandleRaw bake_static_scene(struct WorldHandle *world) {
    struct ColliderRequest req[STATIC_COUNT];
    for (int i = 0; i < STATIC_COUNT; ++i) req[i] = (struct ColliderRequest){ 0 };
    for (int c = 0; c < COLS; ++c)
        for (int r = 0; r < ROWS; ++r)
            cuboid_request(&req[c * ROWS + r], (c - COLS / 2) * 2.0, 0.0,
                           (r - ROWS / 2) * 2.0, 1.0, 0.5, 1.0, 0.0);
    cuboid_request(&req[COLS * ROWS],      8.0, 0.9, -8.0, 2.0, 0.1, 2.0,  0.35);
    cuboid_request(&req[COLS * ROWS + 1], -8.0, 0.9,  8.0, 2.0, 0.1, 2.0, -0.35);

    struct Box3DPreset preset = box3d_preset_sticky();
    ColliderHandleRaw handles[STATIC_COUNT];  // out_capacity must be at least count
    uint32_t written = world_merge_static_shapes(world, req, STATIC_COUNT, preset,
                                                 handles, STATIC_COUNT);
    return written == 1 ? handles[0] : 0;     // one handle for 402 requests
}"##;

const SCENE_GROUPS_C: &str = r##"// Memberships: what this part is. Filter: what it may touch. The ABI builds the
// pair with the AND test, so both directions must agree.
req[i].collision_groups     = (struct InteractionGroupsDesc){ 0x1u, 0x2u };  // scenery
req[i].solver_groups        = (struct InteractionGroupsDesc){ 0x1u, 0x2u };
ball_req.collision_groups   = (struct InteractionGroupsDesc){ 0x2u, 0x1u };  // props
ball_req.solver_groups      = (struct InteractionGroupsDesc){ 0x2u, 0x1u };

// active_events is a key field: set it on every request that has to report.
req[i].active_events = 0x2;            // 0b0010 = ActiveEvents::CONTACT_FORCE_EVENTS

// The batch has no threshold field. After insertion: one call per returned handle.
collider_set_contact_force_event_threshold(world, static_scene, 500.0);

// Contact-force events arrive after a step, as compound-to-mover pairs.
struct ContactForceEventRecord ev = world_get_contact_force_event(world, 0);
double peak = ev.max_force_magnitude;  // collider1 / collider2 name the pair"##;

const SCENE_PRESET_C: &str = r##"struct Box3DPreset standard = box3d_preset_default();  // friction 0.6, restitution 0.2
struct Box3DPreset sticky   = box3d_preset_sticky();   // friction 0.9, restitution 0.0
struct Box3DPreset bouncy   = box3d_preset_bouncy();   // friction 0.2, restitution 0.7

// A zeroed preset switches every replacement off, which is the only way a
// request can express a real 0.0 friction or 0.0 restitution.
struct Box3DPreset raw = (struct Box3DPreset){ 0 };
struct ColliderRequest flat = { 0 };
flat.shape.shape_type = 1;                 // Cuboid
flat.shape.a = 1.0;
flat.shape.b = 0.5;
flat.shape.c = 1.0;
flat.friction = 0.0;                       // raw: stays 0.0   | standard: becomes 0.6
flat.restitution = 0.0;                    // raw: stays 0.0   | standard: becomes 0.2
flat.erosion_margin = 0.0;                 // raw: stays 0.0   | standard: becomes 0.01"##;

const SCENE_PITFALL_C: &str = r##"// Zero-initialised requests leave both group masks at 0. Nothing fills them in.
struct ColliderRequest r = { 0 };
r.shape.shape_type = 1;
r.shape.a = 1.0;
r.shape.b = 0.5;
r.shape.c = 1.0;
r.translation = (struct Vec3){ 0.0, 0.0, 0.0 };
r.rotation = (struct Quat){ 0.0, 0.0, 0.0, 1.0 };
// r.collision_groups == { 0, 0 } and r.solver_groups == { 0, 0 }

// AND test of two empty masks: (0 & 0) != 0 is false, so no pair ever passes.
// world_merge_static_shapes still returns 1 handle and last_error_code() stays
// ERR_OK, so the bake reports success and the part is inert.

// The whole fix: give every request real masks before the bake.
r.collision_groups = (struct InteractionGroupsDesc){ 0x1u, 0x1u };
r.solver_groups = (struct InteractionGroupsDesc){ 0x1u, 0x1u };"##;

const SCENE_FULL_C: &str = r##"// scene.c - bake 402 static parts into one compound, query it, run a ball over it.
// build: cc scene.c -I crates/mps-core/include -L target/release -lmps -lm
#include <math.h>
#include <stdio.h>
#include "rigid_body.h"

#define COLS 20
#define ROWS 20
#define STATIC_COUNT (COLS * ROWS + 2)

static struct InteractionGroupsDesc pair(unsigned memberships, unsigned filter) {
    struct InteractionGroupsDesc g = { memberships, filter };
    return g;
}

static void cuboid_request(struct ColliderRequest *r, double x, double y, double z,
                           double hx, double hy, double hz, double tilt_x) {
    r->shape.shape_type = 1;                  // 1 = Cuboid
    r->shape.a = hx;
    r->shape.b = hy;
    r->shape.c = hz;
    r->translation = (struct Vec3){ x, y, z };
    r->rotation = (struct Quat){ sin(0.5 * tilt_x), 0.0, 0.0, cos(0.5 * tilt_x) };
    r->friction = 0.9;                        // one material: one merge group
    r->density = 1.0;
    r->collision_groups = pair(0x1u, 0x1u);
    r->solver_groups = pair(0x1u, 0x1u);
    r->active_events = 0x2;                   // CONTACT_FORCE_EVENTS
    r->erosion_margin = 0.0;                  // take the preset margin
}

int main(void) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    if (world == NULL) return 1;

    struct ColliderRequest req[STATIC_COUNT];
    for (int i = 0; i < STATIC_COUNT; ++i) req[i] = (struct ColliderRequest){ 0 };
    for (int c = 0; c < COLS; ++c)
        for (int r = 0; r < ROWS; ++r)
            cuboid_request(&req[c * ROWS + r], (c - COLS / 2) * 2.0, 0.0,
                           (r - ROWS / 2) * 2.0, 1.0, 0.5, 1.0, 0.0);
    cuboid_request(&req[COLS * ROWS],      8.0, 0.9, -8.0, 2.0, 0.1, 2.0,  0.35);
    cuboid_request(&req[COLS * ROWS + 1], -8.0, 0.9,  8.0, 2.0, 0.1, 2.0, -0.35);

    struct Box3DPreset preset = box3d_preset_sticky();
    ColliderHandleRaw scene[STATIC_COUNT];    // out_capacity >= count, not >= 1
    uint32_t written = world_merge_static_shapes(world, req, STATIC_COUNT, preset,
                                                 scene, STATIC_COUNT);
    if (written != 1 || last_error_code() != ERR_OK) return 2;

    // The query answers with the compound itself, part count included.
    struct RayHit hit = query_cast_ray(world,
        (struct Vec3){ 0.0, 6.0, -18.0 }, (struct Vec3){ 0.0, -1.0, 0.0 },
        20.0, Bool_TRUE, (struct QueryFilterDesc){ 0 });
    if (hit.collider == 0) return 3;
    printf("ray hit the scene at y = %.3f, %llu parts\n",
           6.0 - hit.time_of_impact,
           (unsigned long long)collider_get_shape_count(world, hit.collider));

    // The same batch attaches the mover's collider; a parented request is never
    // merged, so it comes back as a handle of its own.
    struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(BodyStatus_Dynamic);
    rigid_body_builder_set_translation(builder, 0.0, 2.0, -18.0);
    RigidBodyHandleRaw ball = world_insert_rigid_body(world, rigid_body_builder_build(builder));

    struct ColliderRequest ball_req = { 0 };
    ball_req.shape.shape_type = 0;             // 0 = Ball
    ball_req.shape.a = 0.35;
    ball_req.translation = (struct Vec3){ 0.0, 0.0, 0.0 };
    ball_req.rotation = (struct Quat){ 0.0, 0.0, 0.0, 1.0 };
    ball_req.friction = 0.4;
    ball_req.restitution = 0.1;
    ball_req.density = 1.0;
    ball_req.collision_groups = pair(0x1u, 0x1u);
    ball_req.solver_groups = pair(0x1u, 0x1u);
    ball_req.body_parent = ball;
    ColliderHandleRaw ball_collider = 0;
    if (world_batch_add_colliders(world, &ball_req, 1, preset,
                                  &ball_collider, 1) != 1) return 4;

    // The batch carries no threshold and no runtime switches: set both here.
    collider_set_contact_force_event_threshold(world, scene[0], 500.0);
    world_apply_runtime_settings(world, 4, 1, 0, 1, 1, 1);

    for (int i = 0; i < 240; ++i) {
        world_step(world, 1.0 / 60.0);
        if (last_error_code() != ERR_OK) return 5;
    }

    struct Vec3 p;
    rigid_body_get_translation_out(world, ball, &p);
    printf("ball at (%.3f, %.3f, %.3f), %u contact-force events\n",
           p.x, p.y, p.z, world_contact_force_event_count(world));

    world_destroy(world);
    return 0;
}"##;

/// Baking a static scene — batch requests, merge keys, presets, groups, limits.
///
/// The prose is in `i18n/locales/*.ftl` (`sc-*`); every C symbol below is
/// declared in `crates/mps-core/include/rigid_body.h`, and every numeric field
/// tag is the one the ABI's shape and transform converters decode.
pub fn SceneTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-scene", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("sc-tag") } }
                h1 { class: "page-title", { t!("sc-title") } }
                p { class: "page-desc", { t!("sc-desc") } }
            }
            div { class: "page-index", "T·11" }
        }

        p { class: "p-lead", { t!("sc-intro") } }

        // ── 1. One request array, one insert ─────────────────────────────
        div { class: "section-card",
            h2 { class: "section-heading", { t!("sc-s1-title") } }
            p { class: "p-lead", { t!("sc-s1-lead") } }
            div { class: "code-block",
                pre { code { { SCENE_REQUEST_C } } }
            }
            p { class: "p-muted", { t!("sc-s1-note") } }
        }

        // ── 2. The merge key ─────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sc-s2-title") } }
            p { class: "p-lead", { t!("sc-s2-lead") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("sc-col-field") } }
                        th { { t!("sc-col-effect") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("sc-row-mat") } }
                            td { { t!("sc-row-mat-why") } }
                        }
                        tr {
                            td { { t!("sc-row-groups") } }
                            td { { t!("sc-row-groups-why") } }
                        }
                        tr {
                            td { { t!("sc-row-events") } }
                            td { { t!("sc-row-events-why") } }
                        }
                        tr {
                            td { { t!("sc-row-sensor") } }
                            td { { t!("sc-row-sensor-why") } }
                        }
                        tr {
                            td { { t!("sc-row-parent") } }
                            td { { t!("sc-row-parent-why") } }
                        }
                    }
                }
            }
            p { class: "p-muted", { t!("sc-s2-pose") } }
            p { class: "p-muted", { t!("sc-s2-groups") } }
            p { class: "p-muted", { t!("sc-s2-solver") } }
            div { class: "code-block",
                pre { code { { SCENE_GROUPS_C } } }
            }
            p { class: "p-note", { t!("sc-s2-events") } }
        }

        // ── 3. Presets and erosion ───────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sc-s3-title") } }
            p { class: "p-lead", { t!("sc-s3-lead") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("sc-col-preset") } }
                        th { { t!("sc-col-friction") } }
                        th { { t!("sc-col-rest") } }
                        th { { t!("sc-col-erosion") } }
                    } }
                    tbody {
                        tr {
                            td { "box3d_preset_default()" }
                            td { "0.6" }
                            td { "0.2" }
                            td { "0.01" }
                        }
                        tr {
                            td { "box3d_preset_sticky()" }
                            td { "0.9" }
                            td { "0.0" }
                            td { "0.01" }
                        }
                        tr {
                            td { "box3d_preset_bouncy()" }
                            td { "0.2" }
                            td { "0.7" }
                            td { "0.005" }
                        }
                    }
                }
            }
            p { class: "p-muted", { t!("sc-s3-erosion") } }
            div { class: "code-block",
                pre { code { { SCENE_PRESET_C } } }
            }
            p { class: "p-note", { t!("sc-s3-zero") } }
            p { class: "p-note", { t!("sc-s3-fields") } }
        }

        // ── 4. Costs, limits, what survives ──────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sc-s4-title") } }
            p { class: "p-lead", { t!("sc-s4-lead") } }
            ul { class: "ul-plain",
                li { { t!("sc-limit-requests") } }
                li { { t!("sc-limit-compound") } }
                li { { t!("sc-limit-buffer") } }
                li { { t!("sc-limit-partial") } }
            }
            h3 { class: "step-title", { t!("sc-s4-keep-title") } }
            ul { class: "ul-plain",
                li { { t!("sc-keep-1") } }
                li { { t!("sc-keep-2") } }
                li { { t!("sc-keep-3") } }
                li { { t!("sc-keep-4") } }
            }
            h3 { class: "step-title", { t!("sc-s4-lose-title") } }
            ul { class: "ul-plain",
                li { { t!("sc-lose-1") } }
                li { { t!("sc-lose-2") } }
                li { { t!("sc-lose-3") } }
                li { { t!("sc-lose-4") } }
            }
        }

        // ── 5. The pitfall ───────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sc-s5-title") } }
            p { class: "p-lead", { t!("sc-s5-lead") } }
            p { class: "p-muted", { t!("sc-s5-solver") } }
            p { class: "p-muted", { t!("sc-s5-measured") } }
            div { class: "code-block",
                pre { code { { SCENE_PITFALL_C } } }
            }
            div { class: "callout-note",
                p { { t!("sc-s5-fix") } }
            }
        }

        // ── 6. The complete bake and run ─────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sc-s6-title") } }
            p { class: "p-lead", { t!("sc-s6-lead") } }
            p { class: "p-muted", { t!("sc-s6-out") } }
            div { class: "code-block",
                pre { code { { SCENE_FULL_C } } }
            }
        }

        }
    }
}
