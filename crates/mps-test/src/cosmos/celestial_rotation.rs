//! C3: celestial rotation semantics test (the data source of table 3 in evidence/convergence.md).
//!
//! The spin field `rotation_rate` has exactly two consumers in the engine:
//! 1. `angular_velocity_of` -> the atmospheric inertial velocity `omega x r` (the drag frame co-rotates with the surface);
//! 2. nothing else (`celestial_acceleration` is a pure gravitational potential with no centrifugal/Coriolis term).
//!
//! Three pins:
//! - surface co-rotating atmosphere speed: Earth's equator ~ 465 m/s eastward (a numerical pin);
//! - a magnitude boundary assertion: omega^2*R (centrifugal) << GM/R^2 (surface gravity), 0.35% -- dropping the centrifugal
//!   term in a pure gravity model is a deliberate trade-off at game scale, and this test pins it as an explicit contract;
//! - a Coriolis deflection smoke test: a body released from rest under only "gravity + co-rotating atmospheric drag" picks up
//!   an eastward (spin-direction) lateral velocity while falling (a direct consequence of the co-rotating drag frame).

#[cfg(test)]
mod tests {
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::gravity::CelestialSource;
    use mps_cosmos::world::{
        CosmosWorld, CosmosWorldConfig, OrbitIntegration, PerturbationConfig, StepResult,
    };
    use mps_formula::celestial_data::EARTH;
    use rapier3d::prelude::Vector;

    fn config() -> CosmosWorldConfig {
        CosmosWorldConfig {
            orbit_integration: OrbitIntegration::Verlet,
            verlet_substeps: 4,
            ..Default::default()
        }
    }

    /// Pin 1: surface co-rotating atmosphere speed = omega x r. Earth's equator 465.1 m/s eastward (+y,
    /// spin axis +z). Tolerance 1 m/s (the model itself is simplified: the axis is fixed at +z).
    #[test]
    fn surface_atmosphere_velocity_is_co_rotating() {
        // Use the same approximation as the engine: omega = (0,0,omega) and r on the equatorial surface -> |omega x r| = omega*R.
        let omega = EARTH.rotation_rate;
        let r_eq = EARTH.equatorial_radius;
        let expected = omega * r_eq;
        // Textbook value 465.1 m/s (Earth spin 7.2921159e-5 rad/s x 6.378e6 m).
        assert!(
            (expected - 465.1).abs() < 1.0,
            "earth equatorial co-rotation speed {expected:.2} m/s should be ~465.1"
        );
        // Direction: omega(+z) x r(+x) = +y (eastward).
        let w = Vector::new(0.0, 0.0, omega);
        let r = Vector::new(r_eq, 0.0, 0.0);
        let v = Vector::new(-w.z * r.y, w.z * r.x, 0.0);
        assert!(v.y > 460.0 && v.z.abs() < 1e-9);
    }

    /// Pin 2: the ratio of the centrifugal magnitude omega^2*R to surface gravity GM/R^2 ~ 3.4e-3 (Earth).
    /// This is the explicit contract for the "celestial_acceleration has no centrifugal term" trade-off:
    /// a 0.35% g deviation is acceptable at game scale; if a more realistic surface equilibrium is wanted later,
    /// open a new CHANGE_LOG entry instead of silently changing the pure-gravity semantics.
    #[test]
    fn centrifugal_term_is_documented_negligible_fraction() {
        let omega = EARTH.rotation_rate;
        let r_eq = EARTH.equatorial_radius;
        let g_surface = EARTH.gm / (r_eq * r_eq);
        let centrifugal = omega * omega * r_eq;
        let ratio = centrifugal / g_surface;
        // Earth's theoretical value 0.00346 (3.46e-3).
        assert!(
            (ratio - 3.46e-3).abs() < 1e-4,
            "earth centrifugal/surface-gravity ratio {ratio:.3e} should be ~3.46e-3"
        );
        assert!(
            ratio < 0.01,
            "centrifugal term must stay sub-percent of surface gravity for the pure-gravity contract to hold"
        );
    }

    /// Pin 3: Coriolis deflection smoke test -- free fall + co-rotating atmospheric drag -> an eastward lateral velocity.
    /// Released from rest at 100 km altitude (relative to the inertial frame); while falling, the super-rotating atmosphere pushes it eastward.
    #[test]
    fn falling_body_drifts_eastward_with_co_rotating_atmosphere() {
        let r_start = EARTH.equatorial_radius + 1.0e5; // altitude 100 km
        let mut world = CosmosWorld::new(config());
        world.add_celestial(CelestialSource::new(&EARTH, 0));
        world.set_central_body(Some(&EARTH));
        let sat = world.insert_body(satellite_builder(
            1000.0,
            Vector::new(r_start, 0.0, 0.0),
            Vector::new(0.0, 0.0, 0.0),
            1.0,
        ));
        world.set_perturbation(
            sat,
            PerturbationConfig {
                enable_drag: true,
                drag_coefficient: 2.2,
                area: 4.0,
                ..Default::default()
            },
        );
        let steps = 6_000usize; // 100 s
        for _ in 0..steps {
            if !matches!(world.step(1.0 / 60.0), StepResult::Stepped(_)) {
                break;
            }
        }
        let st = world.body_state(sat).expect("sat alive");
        // Falling for 100 s: the radial speed is of order 1 km/s, while the lateral (+y) component should grow from 0
        // with the co-rotating atmosphere (drag frame = omega x r pushes the falling body eastward). A
        // directionality pin; the exact value depends on the drag parameters and is not locked down here.
        assert!(
            st.velocity.y > 0.0,
            "falling body must drift eastward (+y, co-rotating drag frame), got {st:?}"
        );
        // Gravity pulls toward -x: the radial velocity is negative.
        assert!(st.velocity.x < 0.0, "must fall toward the planet: {st:?}");
    }

    /// Compare the fixed +z spin convention with an IAU 2006/2000A orientation.
    ///
    /// The reference matrix and its input values are ERFA's `eraC2t06a` regression
    /// vector (t_erfa_c.c, `t_c2t06a`): TT=UT1=MJD 53736, xp=2.55060238e-7 rad,
    /// yp=1.860359247e-6 rad. The matrix maps GCRS coordinates to ITRS coordinates.
    /// ERFA forms it as RPOM * R3(ERA) * RC2I; the fixed-axis comparison retains only
    /// R3(ERA), with ERA computed from UT1 using the IAU 2000 expression.
    #[test]
    fn fixed_axis_direction_difference_against_iau_reference() {
        // ERFA's published c2t06a matrix for TT=UT1=2400000.5 + 53736.0.
        let c2t = [
            [
                -0.181_033_212_830_589_73,
                0.983_476_980_693_859_2,
                0.000_065_555_509_629_984_36,
            ],
            [
                -0.983_476_813_413_621_5,
                -0.181_033_220_364_913_1,
                0.000_574_980_084_490_559_4,
            ],
            [
                0.000_577_347_402_474_854_6,
                0.000_039_618_168_296_326_906,
                0.999_999_832_550_174_8,
            ],
        ];

        // The IAU Earth Rotation Angle uses UT1, not TT.
        let ut1_jd = 2_400_000.5 + 53_736.0;
        let days_since_j2000: f64 = ut1_jd - 2_451_545.0;
        let turns: f64 = 0.779_057_273_264_0 + 1.002_737_811_911_354_6 * days_since_j2000;
        let era = std::f64::consts::TAU * turns.rem_euclid(1.0);
        assert!(
            (era - 1.752_833_255_303_65).abs() < 5e-14,
            "IAU 2000 ERA at UT1 MJD 53736 is {era:.15} rad"
        );

        // Apply both celestial-to-terrestrial rotations to the GCRS +x direction.
        let reference = [c2t[0][0], c2t[1][0], c2t[2][0]];
        let fixed_axis = [era.cos(), -era.sin(), 0.0];
        let dot = reference
            .iter()
            .zip(fixed_axis)
            .map(|(a, b)| a * b)
            .sum::<f64>()
            .clamp(-1.0, 1.0);
        let separation_arcsec = dot.acos().to_degrees() * 3600.0;

        // ERFA reference-column vs the ERA-only +z-axis model: about 119.09 arcsec.
        assert!(
            (separation_arcsec - 119.086_456_84).abs() < 1e-4,
            "fixed +z axis differs from the IAU reference by {separation_arcsec:.8} arcsec"
        );
    }
}
