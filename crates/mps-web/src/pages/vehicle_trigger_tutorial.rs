use dioxus::prelude::*;
use dioxus_i18n::t;

const EX_S8_C1: &str = r##"long car = vehicleControllerCreate(world,
        1 /* Cuboid */, 1.0, 0.3, 2.0, 0,                // chassis half-extents
        0, 20, 0);                                       // spawn point
int vid = (int) car;

for (double x : new double[] {-0.9, 0.9})
    for (double z : new double[] {-1.5, 1.5})
        vehicleControllerAddWheel(world, vid,
                x, 0, z,          // suspension anchor in chassis space
                0, -1, 0,         // suspension direction (down)
                0, 0, -1,         // axle direction
                0.3,              // suspension rest length
                0.4,              // wheel radius
                24.0, 0.8, 0.8,   // stiffness / compression damping / relaxation damping
                1.5,              // side friction slip
                0.3,              // max suspension travel
                6000.0,           // max suspension force
                0.5);             // side friction stiffness

vehicleControllerSetEngineForce(world, vid, 0, 1200);  // per wheel
vehicleControllerSetSteering(world, vid, 0, Math.toRadians(6));
vehicleControllerUpdate(world, vid, dt);               // inject suspension/tyre forces
worldStep(world, dt);"##;
const EX_S9_C1: &str = r##"long zone = sensorZoneCreate(world,
        1 /* Cuboid */, 1.5, 1.0, 0.2, 0,                // a door-shaped volume
        0, 1, 0);
int zid = (int) zone;

sensorZoneSetEdge(world, zid, 1);        // fire only on the rising edge

// each frame
worldStep(world, dt);
if (sensorZonePoll(world, zid) && sensorZoneIsTriggered(world, zid)) {
    int n = sensorZoneContactCount(world, zid);
    sensorZoneGetContacts(world, zid, contacts.address(), n);   // array of ColliderHandleRaw
    sensorZoneConsume(world, zid);       // consume it so it cannot fire twice
}"##;

/// Vehicles and trigger zones — a focused tutorial split out of the old examples chapter.
pub fn VehicleTriggerTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-vehicle-trigger", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("tut-vt-tag") } }
                h1 { class: "page-title", { t!("tut-vt-title") } }
                p { class: "page-desc", { t!("tut-vt-desc") } }
            }
            div { class: "page-index", "T·6" }
        }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ex-s8-title") } }
                div { class: "code-block",
                    pre { code { { EX_S8_C1 } } }
                }
                p { class: "p-muted", { t!("ex-s8-p2") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ex-s9-title") } }
                div { class: "code-block",
                    pre { code { { EX_S9_C1 } } }
                }
                p { class: "p-muted", { t!("ex-s9-p2") } }
            }

        }
    }
}
