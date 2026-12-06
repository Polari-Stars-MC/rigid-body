//! `rapier` entries whose purpose is `events`: the event, sensor and recording streams.

pub mod debug_recording;
#[allow(clippy::module_inception)] // the purpose folder and its leaf share a name by design
pub mod events;
pub mod sensor;
