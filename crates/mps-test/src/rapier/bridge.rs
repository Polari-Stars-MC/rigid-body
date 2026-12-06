#[cfg(test)]
mod tests {
    use mps_core::rapier::bridge::*;
    use mps_core::rapier::ffi::Vec3;

    #[test]
    fn write_vec3_to_slot_roundtrips() {
        let mut buf = [0.0f64; 3];
        let slot = buf.as_mut_ptr() as i64;
        let v = Vec3 {
            x: 1.5,
            y: -2.5,
            z: 3.5,
        };
        assert!(write_vec3_to_slot(slot, v));
        assert!((buf[0] - 1.5).abs() < 1e-15);
        assert!((buf[1] + 2.5).abs() < 1e-15);
        assert!((buf[2] - 3.5).abs() < 1e-15);
    }

    #[test]
    fn write_vec3_rejects_null() {
        assert!(!write_vec3_to_slot(0, Vec3::default()));
    }

    #[test]
    fn direct_buffer_slice_null_returns_none() {
        // SAFETY: address 0 is rejected before any pointer is constructed.
        assert!(unsafe { direct_double_buffer_as_slice(0, 10) }.is_none());
        assert!(unsafe { direct_byte_buffer_as_slice(0, 10) }.is_none());
    }
}
