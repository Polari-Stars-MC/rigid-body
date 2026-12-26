#[cfg(test)]
mod tests {
    use mps_molecular::vec3::Vec3;

    #[test]
    fn arithmetic_preserves_components_and_norm() {
        let a = Vec3::new(1.0, 2.0, 2.0);
        let b = Vec3::new(0.0, 1.0, 0.0);
        assert!((a.norm() - 3.0).abs() < 1.0e-12);
        assert!((a.dot(b) - 2.0).abs() < 1.0e-12);
        let sum = a + b;
        assert_eq!(sum, Vec3::new(1.0, 3.0, 2.0));
        let difference = a - b;
        assert_eq!(difference, Vec3::new(1.0, 1.0, 2.0));
        assert_eq!(-a, Vec3::new(-1.0, -2.0, -2.0));
        assert_eq!(a * 2.0, Vec3::new(2.0, 4.0, 4.0));
        assert_eq!(a / 2.0, Vec3::new(0.5, 1.0, 1.0));
        assert!(!Vec3::new(f64::NAN, 0.0, 0.0).is_finite());
    }
}
