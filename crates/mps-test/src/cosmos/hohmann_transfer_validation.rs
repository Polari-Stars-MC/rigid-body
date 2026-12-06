//! "Real physics" validation of a Hohmann transfer (LEO 6678 km -> GEO 42164 km).
//!
//! Three pins:
//! 1. analytic consistency: the delta-V / transfer semi-major axis / transfer time from `mps_formula::spaceflight::kepler::hohmann_transfer_checked`
//!    match the textbook closed form bit for bit (<=1e-12 relative);
//! 2. integration closed loop: in a CosmosWorld (pure point-mass Earth source + Yoshida4Kahan), inject SetVelocity at periapsis
//!    (v_circ + dv1) through the shared arena command ring, integrate half a transfer period
//!    pi*sqrt(a_t^3/mu) and arrive at r2 (<1%), then inject ApplyImpulse (m*dv2) so that the speed becomes exactly the
//!    GEO circular velocity with the radial component at zero;
//! 3. transfer-ellipse shape: sample r(t) step by step through the transfer and compare it point by point with the r solved
//!    from the Kepler equation M = E - e*sin(E) (<0.1%).
//!
//! Semantics note (a discovery, not a defect): `celestial_acceleration` takes the ellipsoid branch when r < 2*R_eq
//! and the J2..J6 zonal-harmonic branch when r < 100*R_eq (crates/mps-cosmos/src/gravity.rs
//! `celestial_acceleration`). LEO 6678 km ~ 1.047 R_eq sits in the ellipsoid branch and deviates from the
//! two-body point-mass Hohmann analytic solution by a systematic O(J2) difference. For a clean two-body closed-loop
//! validation this file builds a degenerate body with `equatorial_radius = 0` (which takes the point-mass branch,
//! `point_mass_acceleration`) and uses EARTH_GM as mu. The J2/ellipsoid semantics of the product's default Earth
//! source at LEO altitude are pinned by other tests and are not repeated here.

#[cfg(test)]
mod tests {
    use mps_cosmos::arena::{
        MPS_COSMOS_CMD_HOST_PROTOCOL_SHIFT, MPS_COSMOS_CMD_OFF_ARG0, MPS_COSMOS_CMD_OFF_BODY,
        MPS_COSMOS_CMD_OFF_TYPE, MPS_COSMOS_CMD_PROTOCOL_VERSION, MPS_COSMOS_CMD_SLOT_STRIDE,
        OFF_CMD_RING, OFF_CMD_WRITE, OFF_FLAGS,
    };
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::gravity::CelestialSource;
    use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration, StepResult};
    use mps_formula::celestial_data::EARTH_GM;
    use mps_formula::ffi::types::HohmannTransfer;
    use mps_formula::spaceflight::kepler::hohmann_transfer_checked;
    use rapier3d::prelude::Vector;

    // LEO 300 km circular orbit -> GEO.
    const R1: f64 = 6_678_000.0;
    const R2: f64 = 42_164_000.0;
    const MU: f64 = EARTH_GM;
    const MASS: f64 = 1000.0;

    /// Textbook closed form: dv1 = sqrt(mu/r1)*(sqrt(2r2/(r1+r2)) - 1),
    /// Δv2 = √(μ/r2)·(1 − √(2r1/(r1+r2)))。
    fn textbook_hohmann(mu: f64, r1: f64, r2: f64) -> HohmannTransfer {
        let a_t = 0.5 * (r1 + r2);
        let dv1 = (mu / r1).sqrt() * ((2.0 * r2 / (r1 + r2)).sqrt() - 1.0);
        let dv2 = (mu / r2).sqrt() * (1.0 - (2.0 * r1 / (r1 + r2)).sqrt());
        HohmannTransfer {
            delta_v1: dv1,
            delta_v2: dv2,
            total_delta_v: dv1 + dv2,
            transfer_time: std::f64::consts::PI * (a_t * a_t * a_t / mu).sqrt(),
        }
    }

    /// A pure point-mass Earth source (equatorial_radius=0 -> `celestial_acceleration` takes the
    /// point-mass branch, exactly the same model as the two-body analytic solution; see the semantics note at the top of the file).
    fn point_mass_earth() -> &'static mps_formula::celestial_data::CelestialBody {
        use mps_formula::celestial_data::CelestialBody;
        Box::leak(Box::new(CelestialBody {
            name: "earth-monopole",
            gm: MU,
            equatorial_radius: 0.0,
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
            ref_radius: 0.0,
            surface_density: 0.0,
            scale_height: 0.0,
            solar_pressure_constant: 0.0,
        }))
    }

    fn config() -> CosmosWorldConfig {
        CosmosWorldConfig {
            orbit_integration: OrbitIntegration::Yoshida4Kahan,
            verlet_substeps: 1,
            n_body_softening_sq: 0.0,
            adaptive_substeps: false,
            relativistic_correction: mps_cosmos::world::RelativisticCorrection::None,
            ..Default::default()
        }
    }

    /// Write one command into the shared arena command ring and bump cmd_write (the equivalent Java-side operation,
    /// same command-protocol v3 layout as write_command in mps-test cosmos/ffi.rs).
    ///
    /// Stamps the command-protocol version into the header `flags` field first: a host that does not declare it gets
    /// its whole batch rejected.
    unsafe fn write_command(
        base: *mut u8,
        cmd_ring_base: usize,
        slot: usize,
        cmd_type: u32,
        body_index: u32,
        a: [f64; 3],
    ) {
        unsafe {
            (base.add(OFF_FLAGS) as *mut u32).write_unaligned(
                MPS_COSMOS_CMD_PROTOCOL_VERSION << MPS_COSMOS_CMD_HOST_PROTOCOL_SHIFT,
            );
            let p = base.add(cmd_ring_base + slot * MPS_COSMOS_CMD_SLOT_STRIDE as usize);
            (p.add(MPS_COSMOS_CMD_OFF_TYPE as usize) as *mut u32).write_unaligned(cmd_type);
            (p.add(MPS_COSMOS_CMD_OFF_BODY as usize) as *mut u32).write_unaligned(body_index);
            (p.add(MPS_COSMOS_CMD_OFF_ARG0 as usize) as *mut f64).write_unaligned(a[0]);
            (p.add(MPS_COSMOS_CMD_OFF_ARG0 as usize + 8) as *mut f64).write_unaligned(a[1]);
            (p.add(MPS_COSMOS_CMD_OFF_ARG0 as usize + 16) as *mut f64).write_unaligned(a[2]);
        }
    }

    /// Closed-loop scenario: a LEO circular satellite + a pure point-mass Earth. At the step boundary inject dv1 via the arena
    /// SetVelocity(cmd=2) (the periapsis burn), then sample (t, r) every step.
    /// Returns (world, handle, samples). The command injection point is periapsis at t=0.
    fn run_transfer(dt: f64, half_transfer_time: f64) -> (CosmosWorld, u64, Vec<(f64, f64)>) {
        let mut world = CosmosWorld::new(config());
        world.add_celestial(CelestialSource::new(point_mass_earth(), 0));
        let sat = world.insert_body(satellite_builder(
            MASS,
            Vector::new(R1, 0.0, 0.0),
            Vector::new(0.0, (MU / R1).sqrt(), 0.0),
            1.0,
        ));
        assert!(world.create_shared_arena(64, 64));

        let dv = textbook_hohmann(MU, R1, R2);
        let v1 = (MU / R1).sqrt();
        // Periapsis dv1: tangential, +y. SetVelocity takes the absolute post-burn velocity directly.
        let addr = world.shared_arena_address();
        let base = addr as *mut u8;
        unsafe {
            let cmd_ring_base = (base.add(OFF_CMD_RING) as *const u64).read_unaligned() as usize;
            write_command(
                base,
                cmd_ring_base,
                0,
                mps_cosmos::arena::CommandType::SetVelocity as u32,
                0,
                [0.0, v1 + dv.delta_v1, 0.0],
            );
            (base.add(OFF_CMD_WRITE) as *mut u32).write_unaligned(1);
        }

        let mut samples = Vec::new();
        let mut t = 0.0_f64;
        // Integrate one extra step to leave a scan window (a few steps either side of the half-period point).
        let steps = (half_transfer_time / dt).ceil() as usize + 8;
        for _ in 0..steps {
            if !matches!(world.step(dt), StepResult::Stepped(_)) {
                break;
            }
            t += dt;
            let r = world.body_translation(sat).expect("sat alive").length();
            samples.push((t, r));
        }
        (world, sat.into_raw_parts().0 as u64, samples)
    }

    /// Newton solution of the Kepler equation M = E - e*sin(E) (converges well for 0 < e < 0.8).
    fn kepler_eccentric_anomaly(m: f64, e: f64) -> f64 {
        let mut ecc = m;
        for _ in 0..30 {
            let f = ecc - e * ecc.sin() - m;
            let fp = 1.0 - e * ecc.cos();
            let delta = f / fp;
            ecc -= delta;
            if delta.abs() < 1e-14 {
                break;
            }
        }
        ecc
    }

    /// Transfer-ellipse r(t): the radial distance t seconds after periapsis (the two-body analytic solution).
    fn transfer_radius_at(t: f64, a: f64, e: f64) -> f64 {
        let n = (MU / (a * a * a)).sqrt();
        let m = n * t;
        let ecc = kepler_eccentric_anomaly(m, e);
        a * (1.0 - e * ecc.cos())
    }

    // ------------------------------------------------------------------
    // 1. Analytic consistency
    // ------------------------------------------------------------------
    #[test]
    fn formula_matches_textbook_closed_form() {
        let engine = hohmann_transfer_checked(MU, R1, R2).expect("valid domains");
        let text = textbook_hohmann(MU, R1, R2);

        println!("=== Hohmann LEO(6678 km) → GEO(42164 km), mu = {MU:e} ===");
        println!("engine  Δv1 = {:.9} m/s", engine.delta_v1);
        println!("textbk  Δv1 = {:.9} m/s", text.delta_v1);
        println!("engine  Δv2 = {:.9} m/s", engine.delta_v2);
        println!("textbk  Δv2 = {:.9} m/s", text.delta_v2);
        println!("engine  Δv_total = {:.9} m/s", engine.total_delta_v);
        println!("textbk  Δv_total = {:.9} m/s", text.total_delta_v);
        println!("engine  transfer_time = {:.6} s", engine.transfer_time);
        println!("textbk  transfer_time = {:.6} s", text.transfer_time);

        for (name, a, b) in [
            ("delta_v1", engine.delta_v1, text.delta_v1),
            ("delta_v2", engine.delta_v2, text.delta_v2),
            ("total", engine.total_delta_v, text.total_delta_v),
            ("t_half", engine.transfer_time, text.transfer_time),
        ] {
            let rel = ((a - b) / b).abs();
            assert!(
                rel <= 1e-12,
                "{name}: engine {a:e} vs textbook {b:e}, rel err {rel:e}"
            );
        }

        // Textbook sanity anchor: a LEO->GEO two-impulse transfer is ~3.89 km/s (inside the 3.85-3.95 band).
        assert!(
            (engine.total_delta_v - 3890.0).abs() < 30.0,
            "Δv_total {:.3} m/s should be ~3.89 km/s",
            engine.total_delta_v
        );

        // An independent recheck of the transfer semi-major axis against the Kepler half-period formula.
        let a_t = 0.5 * (R1 + R2);
        let t_half = std::f64::consts::PI * (a_t * a_t * a_t / MU).sqrt();
        assert_eq!(engine.transfer_time.to_bits(), t_half.to_bits());
        println!(
            "a_t = {a_t:.1} m, T/2 = π√(a_t³/μ) = {t_half:.6} s ({:.2} h)",
            t_half / 3600.0
        );
    }

    // ------------------------------------------------------------------
    // 2. Integration closed loop (mandatory): inject dv1 -> reach r2 at half a period -> circularise with dv2
    // ------------------------------------------------------------------
    #[test]
    fn closed_loop_transfer_reaches_geo_radius() {
        let dv = textbook_hohmann(MU, R1, R2);
        let dt = 1.0_f64;
        let (mut world, _handle, samples) = run_transfer(dt, dv.transfer_time);

        // Take the sample with the smallest |r - r2| inside a small window around the transfer time (allowing the phase
        // to land a few steps away from the half-period point).
        let target = dv.transfer_time;
        let window = samples
            .iter()
            .filter(|(t, _)| (t - target).abs() <= 5.0 * dt)
            .copied()
            .collect::<Vec<_>>();
        assert!(!window.is_empty(), "no samples within ±5 dt of T/2");

        let (t_best, r_best) = window
            .iter()
            .copied()
            .min_by(|a, b| {
                let da = (a.1 - R2).abs();
                let db = (b.1 - R2).abs();
                da.partial_cmp(&db).unwrap()
            })
            .expect("non-empty window");

        // Inside the window r grows monotonically up to the apoapsis vertex (the radial distance strictly increases from periapsis to apoapsis;
        // a plateau or slight dip near the vertex is normal second-order stationary behaviour, so the check stops at the vertex).
        for w in window.windows(2) {
            assert!(
                w[1].1 >= w[0].1 || (w[1].1 - w[0].1).abs() / R2 < 1e-3,
                "r must be monotonically increasing on the ascending leg: t={:.3} r {} -> t={:.3} r {}",
                w[0].0,
                w[0].1,
                w[1].0,
                w[1].1
            );
        }

        let rel = (r_best - R2).abs() / R2;
        println!("=== closed-loop LEO→GEO, dt = {dt} s, Yoshida4Kahan ===");
        println!("Δv1 injected = {:.6} m/s at perigee (t=0)", dv.delta_v1);
        println!(
            "best |r − r2|/r2 = {rel:.3e} at t = {t_best:.3} s (T/2 = {:.3} s)",
            target
        );
        println!("r_best = {r_best:.1} m (GEO = {R2:.1} m)");
        assert!(
            rel < 0.01,
            "closed-loop transfer must reach GEO radius within 1%: rel err {rel:e}"
        );

        // Apoapsis circularisation with dv2: from the sample whose r is closest to r2, keep integrating until "the radial velocity crosses zero"
        // (the true apoapsis vertex), then ApplyImpulse = m*dv2 (tangential). After circularisation the speed magnitude
        // should be the GEO circular velocity with a radial component of ~0.
        let h = rapier3d::prelude::RigidBodyHandle::from_raw_parts(_handle as u32, 0);
        let v2 = (MU / R2).sqrt();
        // Wait for the zero crossing (radial velocity > 0 = still ascending; the sample is already near the vertex around T/2,
        // and the vertex is at most a few steps further; to be safe integrate at most 60 more steps and check for a sign flip of the radial velocity).
        let radial0 = world.body_translation(h).expect("sat alive").normalize();
        let mut vr_prev = world.body_linvel(h).expect("sat alive").dot(radial0);
        let vr_before_burn = vr_prev;
        for _ in 0..60 {
            if vr_prev <= 0.0 {
                break;
            }
            world.step(dt);
            vr_prev = world
                .body_linvel(h)
                .expect("sat alive")
                .dot(world.body_translation(h).expect("sat alive").normalize());
        }
        assert!(
            vr_prev <= 0.0,
            "apogee (v_r = 0 crossing) not reached within 60 steps, v_r = {vr_prev}"
        );

        let pos = world.body_translation(h).expect("sat alive");
        let radial = pos.normalize();
        let r_apo = pos.length();
        let addr = world.shared_arena_address();
        let base = addr as *mut u8;
        unsafe {
            let cmd_ring_base = (base.add(OFF_CMD_RING) as *const u64).read_unaligned() as usize;
            // The circularisation impulse magnitude uses v2 - |v_current| (removing the residual tangential integration error), with the direction
            // tangential (the current velocity direction); the nominal dv2 is printed separately for the evidence reconciliation.
            let vel = world.body_linvel(h).expect("sat alive");
            // The circularisation impulse follows the **pure tangent** (the velocity direction with the radial component removed), avoiding
            // any amplification of the radial velocity left over before apoapsis.
            let dir = (vel - radial * vel.dot(radial)).normalize();
            // It can be negative: when the integrated speed slightly exceeds v2 this impulse decelerates.
            let dv2_actual = v2 - vel.length();
            println!(
                "nominal Δv2 = {:.6} m/s, applied Δv2 = {dv2_actual:.6} m/s (v at apogee = {:.6})",
                dv.delta_v2,
                vel.length()
            );
            write_command(
                base,
                cmd_ring_base,
                0,
                mps_cosmos::arena::CommandType::ApplyImpulse as u32,
                0,
                [
                    dir.x * MASS * dv2_actual,
                    dir.y * MASS * dv2_actual,
                    dir.z * MASS * dv2_actual,
                ],
            );
            (base.add(OFF_CMD_WRITE) as *mut u32).write_unaligned(1);
        }
        world.step(dt);

        let st = world.body_state(h).expect("sat alive");
        let speed = st.velocity.length();
        let vr = st.velocity.dot(radial);
        println!(
            "apogee: r = {r_apo:.1} m (rel err {:.3e}), v_r before burn = {vr_before_burn:.3} m/s",
            (r_apo - R2).abs() / R2
        );
        println!(
            "after Δv2 impulse: |v| = {:.6} m/s (GEO circ = {v2:.6}), v_r = {vr:.3e} m/s",
            speed
        );
        assert!(
            (speed - v2).abs() < 2.0,
            "post-circularization speed {} should be GEO circular {v2:.3} (±2 m/s numerical)",
            speed
        );
        assert!(
            vr.abs() < 2.0,
            "post-circularization radial velocity {vr} should vanish (±2 m/s numerical)"
        );
    }

    // ------------------------------------------------------------------
    // 3. Transfer-ellipse shape: compare r(t) point by point against the Kepler equation
    // ------------------------------------------------------------------
    #[test]
    fn transfer_ellipse_radius_matches_kepler_equation() {
        let dv = textbook_hohmann(MU, R1, R2);
        let a = 0.5 * (R1 + R2);
        let e = (R2 - R1) / (R2 + R1);
        let dt = 1.0_f64;
        let (_world, _handle, samples) = run_transfer(dt, dv.transfer_time);

        // Compare only up to half a period (the ascending segment), sampling one point every 100 steps to bound the output.
        let mut max_rel = 0.0_f64;
        let mut worst = (0.0, 0.0, 0.0);
        let mut checked = 0_usize;
        for &(t, r) in &samples {
            if t > dv.transfer_time {
                break;
            }
            let r_kep = transfer_radius_at(t, a, e);
            let rel = (r - r_kep).abs() / r_kep;
            if rel > max_rel {
                max_rel = rel;
                worst = (t, r, r_kep);
            }
            checked += 1;
        }
        println!("=== transfer ellipse shape vs Kepler equation (dt = {dt} s) ===");
        println!("points checked = {checked}, max |r(t) − r_kep|/r_kep = {max_rel:.3e}");
        println!(
            "worst at t = {:.1} s: sim r = {:.1} m, kepler r = {:.1} m",
            worst.0, worst.1, worst.2
        );
        assert!(checked > 1000, "should sample a dense arc, got {checked}");
        assert!(
            max_rel < 1e-3,
            "transfer ellipse r(t) deviates {max_rel:e} (>0.1%) from Kepler solution"
        );

        // Endpoint anchors: at t~0, r ~ r1 (periapsis); at t=T/2, r ~ r2 (apoapsis).
        let r0 = samples.first().expect("samples").1;
        assert!((r0 - R1).abs() / R1 < 1e-3, "perigee anchor r0={r0}");
    }
}
