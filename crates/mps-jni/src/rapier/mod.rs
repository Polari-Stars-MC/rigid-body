//! JNI entries that drive `rapier`.
//!
//! Second level: the purpose of the entry. Third level: the MPS module it belongs to.

pub mod diagnostics;
pub mod events;
pub mod gpu;
pub mod lifecycle;
pub mod query;
pub mod readback;
pub mod simulate;
pub mod state;
