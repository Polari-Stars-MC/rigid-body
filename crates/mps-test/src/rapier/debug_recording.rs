#[cfg(test)]
mod tests {
    use mps_core::rapier::debug_recording::{debug_recording_start, debug_recording_stop};
    use mps_core::rapier::error::ERR_OK;
    use mps_core::rapier::ffi::Vec3;
    use mps_core::rapier::world::{world_create, world_destroy};

    #[test]
    fn start_stop_without_frames_is_a_no_op() {
        let world = world_create(Vec3::default());
        assert!(!world.is_null());
        assert_eq!(debug_recording_start(world, 8), ERR_OK);
        assert_eq!(debug_recording_stop(world), 0);
        world_destroy(world);
    }
}
