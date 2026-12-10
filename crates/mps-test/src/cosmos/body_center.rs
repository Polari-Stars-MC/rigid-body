//! Test mirror for `mps_cosmos::body_center`.
//!
//! No `CosmosWorld`: the module only forwards formula queries and never writes
//! a rigid body.

#[cfg(test)]
mod tests {
    use mps_cosmos::body_center::{propellant_center, velocity_after_center_shift};
    use mps_formula::ffi::Vec3;

    /// Half the propellant consumed leaves the composite center closer to the
    /// dry center than the full tank does.
    #[test]
    fn half_consumed_center_is_closer_to_dry_than_full() {
        let dry = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        let full = Vec3 {
            x: 0.0,
            y: 4.0,
            z: 0.0,
        };
        let dry_mass = 100.0;
        let propellant_mass = 100.0;

        let full_center =
            propellant_center(dry_mass, dry, propellant_mass, full, 0.0).expect("full tank");
        let half = propellant_center(dry_mass, dry, propellant_mass, full, propellant_mass * 0.5)
            .expect("half consumed");

        let dist = |center: Vec3| {
            let dx = center.x - dry.x;
            let dy = center.y - dry.y;
            let dz = center.z - dry.z;
            (dx * dx + dy * dy + dz * dz).sqrt()
        };
        assert!(
            dist(half) < dist(full_center),
            "half-consumed center must sit closer to the dry center than the full tank"
        );
    }

    /// A center shift applies no external force, so `(1, -2, 3.5)` is copied bitwise.
    #[test]
    fn velocity_after_center_shift_keeps_components() {
        let velocity = Vec3 {
            x: 1.0,
            y: -2.0,
            z: 3.5,
        };
        let kept = velocity_after_center_shift(velocity).expect("finite velocity");
        assert_eq!(kept.x, velocity.x);
        assert_eq!(kept.y, velocity.y);
        assert_eq!(kept.z, velocity.z);
    }
}
