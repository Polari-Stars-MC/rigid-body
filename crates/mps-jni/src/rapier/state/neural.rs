//! `rapier` / `state` / `neural`: 1 JNI entry.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(int neuralBoundsRequiredWeightCount(int hidden_width, int hidden_layers) {
    neu::neural_bounds_required_weight_count(checked_u32_from_jint(hidden_width), checked_u32_from_jint(hidden_layers)) as jint
});
