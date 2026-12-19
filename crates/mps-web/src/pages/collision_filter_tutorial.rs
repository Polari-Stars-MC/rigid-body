use dioxus::prelude::*;
use dioxus_i18n::t;

// The code stays in module-level constants, not in `rsx!` string literals: a
// literal inside `rsx!` is parsed as a format string, so a brace in C or Java
// would start an interpolation. Interpolating the constant as an expression
// renders the text verbatim.

const FLT_GROUPS_C: &str = r##"// Memberships is what a collider is; filter is what it accepts. The pair
// passes only when both directions meet, so one narrow side is enough.

static struct InteractionGroupsDesc groups(unsigned memberships, unsigned filter) {
    struct InteractionGroupsDesc g = { memberships, filter };
    return g;
}

// The scene's own bits, not an engine enum.
#define TEAM_A  0x1u   // the player and its bullets
#define TEAM_B  0x2u   // teammates
#define WORLD   0x4u   // level geometry and props
#define GATE    0x8u   // trigger volumes

// Bullet: TEAM_A, admitting only the world.
collider_builder_set_collision_groups(bullet_hull, groups(TEAM_A, WORLD));

// Teammate: TEAM_B, admitting the world and the player. The bullet already
// refuses TEAM_B, so the bullet-to-teammate pair fails on the bullet side.
collider_builder_set_collision_groups(mate_hull, groups(TEAM_B, WORLD | TEAM_A));

// Nothing below reads these masks back; keep the intended pair in the host."##;

const FLT_SOLVER_C: &str = r##"// Collision groups decide whether the pair exists. Solver groups decide
// whether an existing pair is allowed to push.
struct ColliderBuilderHandle *hull = collider_builder_create_sphere(
    (struct Sphere){ { 0.0, 0.0, 0.0 }, 0.5 });

collider_builder_set_collision_groups(hull, groups(TEAM_A, WORLD | TEAM_B));
collider_builder_set_solver_groups(hull, groups(TEAM_A, WORLD));

// A solver-filtered pair is still a contact pair: it is still created, still
// reports contact events, and only loses the rigid impulses.

// The same two writes after insertion, on the handle the insert returned.
ColliderHandleRaw hull_handle = world_insert_collider(world, collider_builder_build(hull));
collider_set_collision_groups(world, hull_handle, groups(TEAM_A, WORLD | TEAM_B));
collider_set_solver_groups(world, hull_handle, groups(TEAM_A, WORLD));"##;

const FLT_SENSOR_C: &str = r##"// One flag, three entry points.
collider_builder_set_sensor(gate_builder, Bool_TRUE);   // before insertion
collider_set_sensor(world, gate_handle, Bool_TRUE);     // after insertion

// The batch channel carries the same flag as a request field.
struct ColliderRequest req = { 0 };
req.is_sensor = Bool_TRUE;

// No getter reads the flag back."##;

const FLT_PROBE_C: &str = r##"struct Sphere probe = { { 3.0, 1.0, 0.0 }, 2.0 };   // centred on the sensor
ColliderHandleRaw hits[8];

// flags 0 filters nothing: the sensor comes back with the solids.
struct QueryFilterDesc plain = { 0 };
uint32_t all = query_intersect_sphere(world, probe, plain, hits, 8);

// The flags word is the engine's own query-filter mask, forwarded as is.
plain.flags = 8u;                                  // 1 << 3: drop sensors
uint32_t solids = query_intersect_sphere(world, probe, plain, hits, 8);

// 1 << 4 does the opposite and keeps only sensors.
plain.flags = 16u;
uint32_t gates_only = query_intersect_sphere(world, probe, plain, hits, 8);"##;

const FLT_PAIR_C: &str = r##"// One exact pair, whatever the masks say. Neither collider changes a bit.
world_set_collision_enabled(world, prop_a_collider, prop_b_collider, Bool_FALSE);

// The two colliders may belong to different bodies or to none at all. The
// switch survives world_step and clears the pair's manifolds on the next one.

// It returns void: there is no getter for the current setting, and mps-jni
// exports no binding for the call."##;

const FLT_QUERY_C: &str = r##"// Per call, not per pair: a query filter can subtract one collider and one
// rigid body, each behind its own switch.
struct QueryFilterDesc probe_filter = { 0 };
probe_filter.exclude_collider = gate;              // one collider handle
probe_filter.use_exclude_collider = Bool_TRUE;     // 0 leaves it in
probe_filter.exclude_rigid_body = player;          // one rigid body handle
probe_filter.use_exclude_rigid_body = Bool_TRUE;

uint32_t kept = query_intersect_sphere(world, probe, probe_filter, hits, 8);

// A group pair is optional here: it is tested only when use_groups is set.
probe_filter.use_groups = Bool_TRUE;
probe_filter.groups = groups(TEAM_A, WORLD);

// The disabled pair is not in this structure. A pair switched off in the
// world still answers as one hit per collider unless the filter names a side."##;

const FLT_QUERY_JAVA: &str = r##"// Eight positional arguments after the shape. The order is fixed.
try (Arena arena = Arena.ofConfined()) {
    MemorySegment out = arena.allocate(8 * 8);   // 8 ColliderHandleRaw slots, u64 each
    int hits = queryIntersectSphere(world, 3.0, 1.0, 0.0, 2.0,
            0,                  // flags: 0 keeps sensors, 8 drops them
            0,                  // memberships
            0,                  // filter
            0,                  // useGroups
            0,                  // excludeCollider
            0,                  // useExcludeCollider
            player,             // excludeRigidBody
            1,                  // useExcludeRigidBody
            out.address(), 8);
}"##;

const FLT_SCENE_C: &str = r##"// filters.c - one scene, four filtering behaviours.
// build: cc filters.c -I crates/mps-core/include -L target/release -lmps
#include <stdio.h>
#include "rigid_body.h"

#define TEAM_A 0x1u   // the player and its bullets
#define TEAM_B 0x2u   // teammates
#define WORLD  0x4u   // level geometry and props
#define GATE   0x8u   // trigger volumes

static struct InteractionGroupsDesc groups(unsigned memberships, unsigned filter) {
    struct InteractionGroupsDesc g = { memberships, filter };
    return g;
}

static RigidBodyHandleRaw falling_body(struct WorldHandle *world, double x, double y, double z,
                                       double vx, double vy, double vz) {
    struct RigidBodyBuilderHandle *b = rigid_body_builder_create(BodyStatus_Dynamic);
    rigid_body_builder_set_translation(b, x, y, z);
    rigid_body_builder_set_linvel(b, (struct Vec3){ vx, vy, vz });
    return world_insert_rigid_body(world, rigid_body_builder_build(b));
}

static ColliderHandleRaw ball_on(struct WorldHandle *world, double radius,
                                 struct InteractionGroupsDesc mask,
                                 RigidBodyHandleRaw body) {
    struct ColliderBuilderHandle *b =
        collider_builder_create_sphere((struct Sphere){ { 0.0, 0.0, 0.0 }, radius });
    collider_builder_set_collision_groups(b, mask);
    return body == 0 ? world_insert_collider(world, collider_builder_build(b))
                     : world_insert_collider_with_parent(world, collider_builder_build(b), body);
}

int main(void) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    if (world == NULL) return 1;

    // The world: one static cuboid whose top face is y = 0.1.
    struct ColliderBuilderHandle *floor_builder =
        collider_builder_create_ex((struct ShapeDesc){ ShapeType_Cuboid, 20.0, 0.1, 20.0, 0.0 });
    collider_builder_set_collision_groups(floor_builder, groups(WORLD, TEAM_A | TEAM_B | WORLD));
    world_insert_collider(world, collider_builder_build(floor_builder));

    // Player: falls onto the world.
    RigidBodyHandleRaw player = falling_body(world, 3.0, 1.0, 0.0, 0.0, 0.0, 0.0);
    ball_on(world, 0.5, groups(TEAM_A, WORLD | TEAM_B | GATE), player);

    // Sensor: the player spawns inside it. Its masks admit the player, so
    // only the sensor flag keeps it from pushing; it still reports overlaps.
    struct ColliderBuilderHandle *gate_builder =
        collider_builder_create_sphere((struct Sphere){ { 3.0, 1.0, 0.0 }, 1.5 });
    collider_builder_set_sensor(gate_builder, Bool_TRUE);
    collider_builder_set_collision_groups(gate_builder, groups(GATE, TEAM_A));
    ColliderHandleRaw gate = world_insert_collider(world, collider_builder_build(gate_builder));

    // Teammate: TEAM_B, standing in the bullet's path.
    RigidBodyHandleRaw mate = falling_body(world, 0.0, 1.0, 4.0, 0.0, 0.0, 0.0);
    ball_on(world, 0.5, groups(TEAM_B, WORLD | TEAM_A), mate);

    // Bullet: TEAM_A, admitting only the world. It and the teammate share no
    // admitted bit in either direction, so it passes through the teammate.
    RigidBodyHandleRaw bullet = falling_body(world, 0.0, 1.0, 8.0, 0.0, 0.0, -20.0);
    ball_on(world, 0.05, groups(TEAM_A, WORLD), bullet);

    // Two props whose masks do admit each other.
    RigidBodyHandleRaw prop_a = falling_body(world, -6.0, 5.0, 0.0, 0.0, 0.0, 0.0);
    ColliderHandleRaw prop_a_collider = ball_on(world, 0.5, groups(WORLD, WORLD), prop_a);

    struct ColliderBuilderHandle *prop_b_builder =
        collider_builder_create_sphere((struct Sphere){ { -6.0, 2.0, 0.0 }, 0.5 });
    collider_builder_set_collision_groups(prop_b_builder, groups(WORLD, WORLD));
    ColliderHandleRaw prop_b_collider =
        world_insert_collider(world, collider_builder_build(prop_b_builder));

    // The explicit exclusion: prop A drops through prop B onto the world.
    world_set_collision_enabled(world, prop_a_collider, prop_b_collider, Bool_FALSE);

    for (int i = 0; i < 120; ++i) world_step(world, 1.0 / 60.0);

    struct Vec3 p, mate_p, bullet_p, prop_p;
    rigid_body_get_translation_out(world, player, &p);
    rigid_body_get_translation_out(world, mate, &mate_p);
    rigid_body_get_translation_out(world, bullet, &bullet_p);
    rigid_body_get_translation_out(world, prop_a, &prop_p);
    printf("player y %.3f  teammate x %.3f  bullet z %.3f  prop y %.3f\n",
           p.y, mate_p.x, bullet_p.z, prop_p.y);

    // A probe centred on the sensor: three hits, then two after each removal.
    struct Sphere probe = { { 3.0, 1.0, 0.0 }, 2.0 };
    ColliderHandleRaw hits[8];

    struct QueryFilterDesc plain = { 0 };
    uint32_t all = query_intersect_sphere(world, probe, plain, hits, 8);

    plain.flags = 8u;                                   // drop sensors
    uint32_t no_sensor = query_intersect_sphere(world, probe, plain, hits, 8);

    struct QueryFilterDesc no_player = { 0 };
    no_player.exclude_rigid_body = player;
    no_player.use_exclude_rigid_body = Bool_TRUE;
    uint32_t no_body = query_intersect_sphere(world, probe, no_player, hits, 8);

    struct QueryFilterDesc no_gate = { 0 };
    no_gate.exclude_collider = gate;
    no_gate.use_exclude_collider = Bool_TRUE;
    uint32_t no_collider = query_intersect_sphere(world, probe, no_gate, hits, 8);

    printf("probe: all %u, no sensors %u, no player body %u, no sensor collider %u\n",
           all, no_sensor, no_body, no_collider);

    // The disabled pair is still two hits: exclusion here is per call.
    struct Sphere prop_probe = { { -6.0, 2.0, 0.0 }, 2.0 };
    uint32_t props_all =
        query_intersect_sphere(world, prop_probe, (struct QueryFilterDesc){ 0 }, hits, 8);

    struct QueryFilterDesc no_b = { 0 };
    no_b.exclude_collider = prop_b_collider;
    no_b.use_exclude_collider = Bool_TRUE;
    uint32_t props_one_less = query_intersect_sphere(world, prop_probe, no_b, hits, 8);

    printf("props: with the disabled pair %u, after excluding prop B %u\n",
           props_all, props_one_less);

    printf("last error %u\n", last_error_code());
    world_destroy(world);
    return 0;
}"##;

/// Collision filtering and layers — one scene with teams, a query-only sensor,
/// a pair switched off by hand and a query filter that subtracts a collider or
/// a rigid body.
///
/// The prose is in `i18n/locales/*.ftl` (`flt-*`); every C symbol below is
/// declared in `crates/mps-core/include/rigid_body.h`, and every Java name is
/// the published JNI surface in `crates/mps-jni`.
pub fn CollisionFilterTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-filters", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("flt-tag") } }
                h1 { class: "page-title", { t!("flt-title") } }
                p { class: "page-desc", { t!("flt-desc") } }
            }
            div { class: "page-index", "T·15" }
        }

        p { class: "p-lead", { t!("flt-intro") } }

        // ── 1. The mask pair ────────────────────────────────────────────
        div { class: "section-card",
            h2 { class: "section-heading", { t!("flt-s1-title") } }
            p { class: "p-lead", { t!("flt-s1-lead") } }
            p { class: "p-muted", { t!("flt-s1-test") } }

            div { class: "code-block",
                pre { code { { FLT_GROUPS_C } } }
            }

            p { class: "p-muted", { t!("flt-s1-default") } }
            p { class: "p-muted", { t!("flt-s1-noread") } }

            div { class: "callout-note",
                p { { t!("flt-s1-java") } }
            }
        }

        // ── 2. Collision groups, solver groups, the pair switch ─────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("flt-s2-title") } }
            p { class: "p-lead", { t!("flt-s2-lead") } }

            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("flt-s2-col-layer") } }
                        th { { t!("flt-s2-col-gates") } }
                        th { { t!("flt-s2-col-still") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("flt-s2-r1-layer") } }
                            td { { t!("flt-s2-r1-gates") } }
                            td { { t!("flt-s2-r1-still") } }
                        }
                        tr {
                            td { { t!("flt-s2-r2-layer") } }
                            td { { t!("flt-s2-r2-gates") } }
                            td { { t!("flt-s2-r2-still") } }
                        }
                        tr {
                            td { { t!("flt-s2-r3-layer") } }
                            td { { t!("flt-s2-r3-gates") } }
                            td { { t!("flt-s2-r3-still") } }
                        }
                    }
                }
            }

            div { class: "code-block",
                pre { code { { FLT_SOLVER_C } } }
            }

            p { class: "p-note", { t!("flt-s2-note") } }
        }

        // ── 3. Sensors ──────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("flt-s3-title") } }
            p { class: "p-lead", { t!("flt-s3-lead") } }

            div { class: "code-block",
                pre { code { { FLT_SENSOR_C } } }
            }

            p { class: "p-muted", { t!("flt-s3-graph") } }

            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("flt-s3-col-bit") } }
                        th { { t!("flt-s3-col-sees") } }
                    } }
                    tbody {
                        tr {
                            td { "1" }
                            td { { t!("flt-s3-flag-1") } }
                        }
                        tr {
                            td { "2" }
                            td { { t!("flt-s3-flag-2") } }
                        }
                        tr {
                            td { "4" }
                            td { { t!("flt-s3-flag-4") } }
                        }
                        tr {
                            td { "8" }
                            td { { t!("flt-s3-flag-8") } }
                        }
                        tr {
                            td { "16" }
                            td { { t!("flt-s3-flag-16") } }
                        }
                    }
                }
            }

            p { class: "p-muted", { t!("flt-s3-query") } }

            div { class: "code-block",
                pre { code { { FLT_PROBE_C } } }
            }

            p { class: "p-muted", { t!("flt-s3-noread") } }

            div { class: "callout-note",
                p { { t!("flt-s3-java") } }
            }
        }

        // ── 4. One pair off, and the query filter ───────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("flt-s4-title") } }
            p { class: "p-lead", { t!("flt-s4-lead") } }

            div { class: "code-block",
                pre { code { { FLT_PAIR_C } } }
            }

            p { class: "p-muted", { t!("flt-s4-nobinding") } }
            p { class: "p-muted", { t!("flt-s4-queries") } }

            div { class: "code-block",
                pre { code { { FLT_QUERY_C } } }
            }

            p { class: "p-muted", { t!("flt-s4-one") } }

            div { class: "callout-note",
                p { { t!("flt-s4-java") } }
            }

            div { class: "code-block",
                pre { code { { FLT_QUERY_JAVA } } }
            }
        }

        // ── 5. The complete scene ───────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("flt-s5-title") } }
            p { class: "p-lead", { t!("flt-s5-lead") } }
            p { class: "p-muted", { t!("flt-s5-groups") } }
            p { class: "p-muted", { t!("flt-s5-what") } }

            div { class: "code-block",
                pre { code { { FLT_SCENE_C } } }
            }
        }

        }
    }
}
