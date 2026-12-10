#[cfg(test)]
mod tests {
    use mps_cosmos::body_ring::illuminated_area;

    /// Radial distance `1.0e8` m at height `0` with area `4` is inside the
    /// ring, so the illuminated area is zero. This does not modify the panel
    /// area and it does not write a rigid body.
    #[test]
    fn illuminated_area_is_zero_inside_the_ring() {
        assert_eq!(illuminated_area(4.0, 1.0e8, 0.0), Some(0.0));
    }

    /// Radial distance `1.0e6` m is outside the ring, so the area is unchanged.
    #[test]
    fn illuminated_area_is_unchanged_outside_the_ring() {
        assert_eq!(illuminated_area(4.0, 1.0e6, 0.0), Some(4.0));
    }

    /// A negative area is rejected rather than rewritten to zero.
    #[test]
    fn illuminated_area_rejects_a_negative_area() {
        assert_eq!(illuminated_area(-4.0, 1.0e8, 0.0), None);
    }
}
