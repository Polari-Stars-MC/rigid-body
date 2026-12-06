//! `rapier` / `lifecycle` / `vehicle`: 3 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// ---- Ray-cast vehicle controller (fifth body type) ----
jni!(long vehicleControllerCreate(long world, int shape_type, double a, double b, double c, double d, double tx, double ty, double tz) {
    handle_or_fail(vc::vehicle_controller_create(wm(world), sd(shape_type,a,b,c,d), v3(tx,ty,tz)) as u64)
});

jni!(int vehicleControllerAddWheel(long world, int id, double ccx, double ccy, double ccz, double dx, double dy, double dz, double axx, double axy, double axz, double rest, double radius, double stiff, double comp, double damp, double slip, double travel, double maxf, double side) {
    vc::vehicle_controller_add_wheel(wm(world), u32_from_jint(id), v3(ccx,ccy,ccz), v3(dx,dy,dz), v3(axx,axy,axz), rest, radius, stiff, comp, damp, slip, travel, maxf, side) as jint
});

jni!(boolean vehicleControllerDestroy(long world, int id) {
    vc::vehicle_controller_destroy(wm(world), u32_from_jint(id)).0 as jbyte
});
