//! JNI entries that drive `cosmos`.
//!
//! Second level: the purpose of the entry. Third level: the MPS module it belongs to.

pub mod lifecycle;
pub mod query;
pub mod readback;
pub mod simulate;
pub mod state;
pub(crate) mod support;
