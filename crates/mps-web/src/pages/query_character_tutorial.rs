use dioxus::prelude::*;
use dioxus_i18n::t;

const EX_S6_C2: &str = r##"public static native long queryCastRay(long world, double ox, double oy, double oz,
        double dx, double dy, double dz, double max_toi, int solid,
        int flags, int memberships, int filter, int use_groups,
        long exclude_collider, int use_exclude_collider,
        long exclude_rigid_body, int use_exclude_rigid_body, long out_hit);

MemorySegment hit = arena.allocate(48);                 // RayHit
long collider = queryCastRay(world,
        0, 2, 0,  0, -1, 0, 100,                        // from (0,2,0) 100 m straight down
        1,                                              // solid = 1
        0, 0, 0, 0,                                     // flags = 0, groups ignored
        0, 0,                                           // no collider exclusion
        myBody, 1,                                      // exclude my own rigid body
        hit.address());

if (collider > 0) {
    double toi = hit.get(ValueLayout.JAVA_DOUBLE, 8);   // distance to impact (m)
    System.out.printf("ground at y = %.3f, collider %d%n", 2 - toi, collider);
}"##;
const EX_S7_C2: &str = r##"long id = characterBodyCreate(world,
        2 /* CapsuleY */, 0.9 /* half_height */, 0.35 /* radius */, 0, 0,
        0, 1, 0);                                        // spawn point
int cid = (int) id;

characterBodySetAutostep(world, cid, 1, 0.35, 0.2, 0);            // 0.35 m steps
characterBodySetSnapToGround(world, cid, 1, 0.5);                 // no floating downhill
characterBodySetSlopeAngles(world, cid, Math.toRadians(50), Math.toRadians(40)); // climb / slide
characterBodySetSlide(world, cid, 1);

MemorySegment mv = arena.allocate(32);               // EffectiveCharacterMovement
boolean grounded = characterBodyMove(world, cid, dx, dy, dz, dt, mv.address());
if (grounded && jumpPressed) characterBodyMove(world, cid, 0, 0.45, 0, dt, mv.address());"##;

/// Queries and characters — a focused tutorial split out of the old examples chapter.
pub fn QueryCharacterTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-query-character", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("tut-qc-tag") } }
                h1 { class: "page-title", { t!("tut-qc-title") } }
                p { class: "page-desc", { t!("tut-qc-desc") } }
            }
            div { class: "page-index", "T·5" }
        }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ex-s6-title") } }
                p { class: "p-lead", { t!("ex-s6-p1") } }
                div { class: "code-block",
                    pre { code { { EX_S6_C2 } } }
                }
                p { class: "p-muted", { t!("ex-s6-p3") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ex-s7-title") } }
                p { class: "p-lead", { t!("ex-s7-p1") } }
                div { class: "code-block",
                    pre { code { { EX_S7_C2 } } }
                }
                p { class: "p-muted", { t!("ex-s7-p3") } }
            }

        }
    }
}
