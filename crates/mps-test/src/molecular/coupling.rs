#[cfg(test)]
mod tests {
    use mps_molecular::{BodyLink, Vec3};

    #[test]
    fn body_link_rejects_negative_stiffness_or_damping() {
        assert!(BodyLink::new(0, 1, Vec3::zero(), 1.0, 0.0).is_some());
        assert!(BodyLink::new(0, 1, Vec3::zero(), -1.0, 0.0).is_none());
        assert!(BodyLink::new(0, 1, Vec3::zero(), 1.0, -0.1).is_none());
        assert!(BodyLink::new(0, 1, Vec3::new(f64::NAN, 0.0, 0.0), 1.0, 0.0).is_none());
    }
}
