//! Atmospheric drag / terminal-velocity physics semantics test.
//!
//! The engine's atmosphere model (`mps-cosmos::perturbation`):
//! - density: `rho(h) = surface_density * exp(-h / scale_height)`
//!   (`spaceflight::atmospheric_density_scale_height`, reference altitude taken at the surface);
//! - drag: a **quadratic law** `a = -0.5*rho*|v_rel|*Cd*A/m * v_rel` with `v_rel = v - omega x r`.
//!
//! Three pins (all use a custom central body from `Box::leak` to control the atmosphere parameters):
//! 1. terminal-velocity magnitude: the steady-state speed of low-altitude free fall (a layer whose density varies slowly with altitude)
//!    `v_t = sqrt(2*m*g / (rho*Cd*A))` agrees with the simulated world (10% tolerance);
//! 2. drag acceleration direction: with pure drag (no gravity) the velocity only decays and never reverses -- the speed decreases
//!    monotonically and the direction stays aligned with the initial velocity (in a static atmosphere drag is strictly antiparallel to velocity);
//! 3. decay law: inside an isodensity layer (scale_height -> infinity) the quadratic law gives
//!    `d|v|/dt = -k*v^2`, i.e. **1/|v| grows linearly with time**, with the slope exactly
//!    `k = 0.5*rho*Cd*A/m` (a least-squares assertion). Note: a linear `ln|v|` (an exponential law) is the signature of
//!    *linear* drag `dv/dt = -k*v`; this engine is quadratic, hence the 1/v slope pin.
//!
//! Reproduction command:
//! ```text
//! cargo test -p mps-test --lib -- drag_terminal_velocity
//! ```
//!
//! Note: this file is not yet wired into `crates/mps-test/src/lib.rs` (the main session hooks it up);
//! once wired, the command above runs.

#[cfg(test)]
mod tests {
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::perturbation::atmosphere_density_at;
    use mps_cosmos::world::{
        CosmosWorld, CosmosWorldConfig, OrbitIntegration, PerturbationConfig, StepResult,
    };
    use mps_formula::celestial_data::{CelestialBody, EARTH};
    use rapier3d::prelude::Vector;

    const DT: f64 = 1.0 / 60.0;

    fn config() -> CosmosWorldConfig {
        CosmosWorldConfig {
            orbit_integration: OrbitIntegration::Verlet,
            verlet_substeps: 4,
            ..Default::default()
        }
    }

    /// Build a custom central body leaked to 'static (the engine API requires `&'static`).
    /// `rotation_rate = 0` -> a static atmosphere, `v_rel = v`, excluding the co-rotation term.
    fn leaked_body(surface_density: f64, scale_height: f64) -> &'static CelestialBody {
        Box::leak(Box::new(CelestialBody {
            name: "test-atmosphere-body",
            gm: EARTH.gm,
            equatorial_radius: EARTH.equatorial_radius,
            flattening: 0.0,
            rotation_rate: 0.0,
            j2: 0.0,
            j3: 0.0,
            j4: 0.0,
            j5: 0.0,
            j6: 0.0,
            max_degree: 0,
            c_coeffs: &[],
            s_coeffs: &[],
            ref_radius: EARTH.equatorial_radius,
            surface_density,
            scale_height,
            solar_pressure_constant: 0.0,
        }))
    }

    fn drag_cfg(cdv: f64, area: f64) -> PerturbationConfig {
        PerturbationConfig {
            enable_drag: true,
            drag_coefficient: cdv,
            area,
            ..Default::default()
        }
    }

    /// Pin 1: terminal-velocity magnitude. A 100 kg sphere with Cd=2.2 and A=1 m^2 is dropped from rest
    /// at 1000 m altitude for 15 s. The quadratic terminal velocity is `v_t = sqrt(2mg/(rho(h)*Cd*A))`, with rho sampled from
    /// the engine's own `atmosphere_density_at` at the current altitude. During the fall the altitude
    /// drops -> the density rises -> v_t falls slowly; the quasi-steady relaxation time tau = v_t/g ~ 2.9 s is
    /// far below the v_t drift timescale, so the measured steady-state speed should hug the current-altitude v_t (10% tolerance).
    #[test]
    fn terminal_velocity_matches_quadratic_drag_formula() {
        let body = leaked_body(1.225, 8_500.0); // surface density and scale height
        let r_start = EARTH.equatorial_radius + 1_000.0;
        let mut world = CosmosWorld::new(config());
        world.add_celestial(mps_cosmos::gravity::CelestialSource::new(body, 0));
        world.set_central_body(Some(body));
        let mass = 100.0;
        let cd = 2.2;
        let area = 1.0;
        let sat = world.insert_body(satellite_builder(
            mass,
            Vector::new(r_start, 0.0, 0.0),
            Vector::new(0.0, 0.0, 0.0),
            1.0,
        ));
        world.set_perturbation(sat, drag_cfg(cd, area));

        let steps = 900usize; // 15 s
        for _ in 0..steps {
            if !matches!(world.step(DT), StepResult::Stepped(_)) {
                break;
            }
        }
        let st = world.body_state(sat).expect("sat alive");
        let speed = st.velocity.length();
        let altitude = st.position.length() - body.equatorial_radius;
        let g = body.gm / st.position.length().powi(2);
        let rho = atmosphere_density_at(body, altitude);
        let v_t = (2.0 * mass * g / (rho * cd * area)).sqrt();

        println!(
            "[terminal_velocity] measured steady speed = {speed:.4} m/s @ altitude {altitude:.1} m, \
             rho = {rho:.6} kg/m^3, local v_t = {v_t:.4} m/s, ratio = {:.4}",
            speed / v_t
        );
        assert!(
            (speed / v_t - 1.0).abs() < 0.10,
            "steady fall speed {speed:.3} m/s must match local terminal velocity \
             {v_t:.3} m/s within 10%"
        );
        // Direction: it should fall toward the planet centre (the radial component points inward).
        let inward = st.position.normalize().dot(st.velocity);
        assert!(inward < 0.0, "must fall inward, radial speed {inward:.3}");
    }

    /// Pin 2: under pure drag (no gravity source, static atmosphere) the velocity only decays and never reverses.
    /// Drag is strictly antiparallel to the velocity -> the speed decreases strictly every step and the direction stays constant (the lateral
    /// component is always 0); any step where the speed rises is a direction-semantics defect.
    #[test]
    fn drag_only_never_accelerates_along_velocity() {
        let body = leaked_body(1.225, 1.0e9); // scale_height -> infinity: constant density throughout
        let mut world = CosmosWorld::new(config());
        world.set_central_body(Some(body)); // set the central body only to get the density, no gravity source
        let sat = world.insert_body(satellite_builder(
            100.0,
            Vector::new(body.equatorial_radius, 0.0, 0.0),
            Vector::new(300.0, 0.0, 0.0),
            1.0,
        ));
        world.set_perturbation(sat, drag_cfg(2.2, 1.0));

        let mut prev_speed = 300.0;
        for _ in 0..360 {
            // 6 s: k*v0*t = 0.0135*300*6 ~ 24 -> the speed has already decayed by ~90%
            assert!(
                matches!(world.step(DT), StepResult::Stepped(_)),
                "world must step"
            );
            let st = world.body_state(sat).expect("sat alive");
            let speed = st.velocity.length();
            assert!(
                speed < prev_speed,
                "pure drag must monotonically decrease speed: {prev_speed:.6} -> {speed:.6}"
            );
            // Direction: in a static atmosphere drag is antiparallel to velocity -> the lateral component stays zero.
            assert!(
                st.velocity.y.abs() < 1e-9 && st.velocity.z.abs() < 1e-9,
                "velocity must stay anti-parallel to drag (no lateral growth): {st:?}"
            );
            prev_speed = speed;
        }
        println!("[drag_direction] speed after 6 s = {prev_speed:.4} m/s (from 300.0)");
        assert!(
            prev_speed < 30.0,
            "drag should have removed most of the speed by now: {prev_speed:.3}"
        );
    }

    /// Pin 3: the decay law inside an isodensity layer. The quadratic law `d|v|/dt = -k*|v|^2` has the
    /// analytic solution `1/|v| = 1/v0 + k*t`; a least-squares linear regression on 1/|v| should give a
    /// slope equal to `k = 0.5*rho*Cd*A/m` (1% tolerance; Verlet with the force recomputed every substep at
    /// dt=1/240 keeps the discretisation error far below 1%).
    #[test]
    fn speed_decay_follows_quadratic_law_inverse_v_linear_in_t() {
        let body = leaked_body(1.225, 1.0e9);
        let mut world = CosmosWorld::new(config());
        world.set_central_body(Some(body));
        let mass = 100.0;
        let cd = 2.2;
        let area = 1.0;
        let sat = world.insert_body(satellite_builder(
            mass,
            Vector::new(body.equatorial_radius, 0.0, 0.0),
            Vector::new(100.0, 0.0, 0.0),
            1.0,
        ));
        world.set_perturbation(sat, drag_cfg(cd, area));

        let k = 0.5 * 1.225 * cd * area / mass; // 0.013475 1/m
        let v0 = 100.0;
        let steps = 480usize; // 8 s：v(8s) = v0/(1+k·v0·t) ≈ 8.6 m/s
        let mut samples: Vec<(f64, f64)> = Vec::new(); // (t, 1/v)
        for i in 0..steps {
            assert!(matches!(world.step(DT), StepResult::Stepped(_)));
            if i % 8 == 7 {
                let t = (i + 1) as f64 * DT;
                let st = world.body_state(sat).expect("sat alive");
                let speed = st.velocity.length();
                assert!(speed > 0.0, "speed must stay positive: {st:?}");
                samples.push((t, 1.0 / speed));
            }
        }
        // least-squares slope.
        let n = samples.len() as f64;
        let (sx, sy, sxx, sxy) = samples
            .iter()
            .fold((0.0, 0.0, 0.0, 0.0), |(sx, sy, sxx, sxy), &(t, y)| {
                (sx + t, sy + y, sxx + t * t, sxy + t * y)
            });
        let slope = (n * sxy - sx * sy) / (n * sxx - sx * sx);
        let t_end = steps as f64 * DT;
        let v_end_expected = v0 / (1.0 + k * v0 * t_end);
        let st = world.body_state(sat).expect("sat alive");
        let v_end_measured = st.velocity.length();

        println!(
            "[decay_law] k = {k:.6} 1/m, fitted slope(1/v vs t) = {slope:.6} 1/m, \
             v(8 s) measured = {v_end_measured:.4} m/s, analytic = {v_end_expected:.4} m/s"
        );
        assert!(
            (slope / k - 1.0).abs() < 0.01,
            "fitted 1/v slope {slope:.6} must equal quadratic-drag k = {k:.6} within 1%"
        );
        assert!(
            (v_end_measured / v_end_expected - 1.0).abs() < 0.02,
            "end speed {v_end_measured:.4} must match analytic v0/(1+k·v0·t) = \
             {v_end_expected:.4} within 2%"
        );
    }
}
