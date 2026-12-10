// ---------------------------------------------------------------------------
// Unit tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use mps_cosmos::radio::*;
    use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig};
    use rapier3d::prelude::Vector;

    /// Default wave speed is vacuum `c` (~3.0e8 m/s). A 1 ms step only covers ~3.0e5 m, which is past every
    /// kilometre-scale receiver used below and still far inside the noise-floor range.
    const STEP_MS: u64 = 1;

    fn node(id: u64, pos: Vector) -> RadioNode {
        RadioNode {
            id,
            pos,
            vel: Vector::ZERO,
            dir: Vector::new(0.0, 0.0, 1.0),
            frequency: 2.4e9,
            power: 50.0,
            sensitivity: 1.0e-15,
            rx_gain: 1.0,
            tx_gain: 1.0,
            beam_angle: std::f64::consts::PI,
            rx_beam_angle: std::f64::consts::PI,
            owner_body: None,
        }
    }

    fn signal(tx_id: u64, tx_pos: Vector) -> ActiveSignal {
        ActiveSignal {
            id: tx_id * 100 + 1,
            birth_ms: 0,
            origin: tx_pos,
            origin_vel: Vector::ZERO,
            origin_dir: Vector::new(1.0, 0.0, 0.0),
            frequency: 2.4e9,
            energy: 50.0,
            tx_gain: 1.0,
            beam_angle: std::f64::consts::PI,
            owner_body: None,
            schedule: Vec::new(),
            cursor: 0,
        }
    }

    fn reflector(handle: u64, pos: Vector, radius: f64) -> ReflectorState {
        ReflectorState {
            handle_raw: handle,
            pos,
            radius,
        }
    }

    #[test]
    fn direct_line_of_sight_reaches() {
        let mut radio = RadioWorld::new();
        radio.register_node(node(1, Vector::new(0.0, 0.0, 0.0)));
        radio.register_node(node(2, Vector::new(1000.0, 0.0, 0.0)));
        radio.submit_signal(ActiveSignal {
            id: 1,
            birth_ms: 0,
            origin: Vector::new(0.0, 0.0, 0.0),
            origin_vel: Vector::ZERO,
            origin_dir: Vector::new(1.0, 0.0, 0.0),
            frequency: 2.4e9,
            energy: 50.0,
            tx_gain: 1.0,
            beam_angle: std::f64::consts::PI,
            owner_body: None,
            schedule: Vec::new(),
            cursor: 0,
        });

        // No celestial occlusion -> direct path
        radio.step(&[], STEP_MS);
        let results = radio.take_results();
        assert_eq!(results.len(), 1);
        assert_eq!(results[0].rx_node_id, 2);
        assert!(results[0].received_power > 0.0);
    }

    #[test]
    fn celestial_body_blocks_direct_path_but_third_body_reflects() {
        // Scenario: a large planet blocks the A->B straight line (direct path unreachable),
        // but A and B can both "see" a small reflector M beside it, so a single reflection off M should arrive.
        let mut radio = RadioWorld::new();
        // A and B are on opposite sides of the large planet (planet radius 4000, A/B 8000 from the origin) -> the straight line passes through the planet and is blocked
        radio.register_node(node(1, Vector::new(-8000.0, 0.0, 0.0)));
        radio.register_node(node(2, Vector::new(8000.0, 0.0, 0.0)));
        radio.submit_signal(ActiveSignal {
            id: 1,
            birth_ms: 0,
            origin: Vector::new(-8000.0, 0.0, 0.0),
            origin_vel: Vector::ZERO,
            origin_dir: Vector::new(1.0, 0.0, 0.0),
            frequency: 2.4e9,
            energy: 50.0,
            tx_gain: 1.0,
            beam_angle: std::f64::consts::PI,
            owner_body: None,
            schedule: Vec::new(),
            cursor: 0,
        });

        // The blocking planet is at the origin; the reflector M sits high to the side and is visible from both A and B
        let bodies = vec![
            ReflectorState {
                handle_raw: 1,
                pos: Vector::ZERO,
                radius: 4000.0,
            },
            ReflectorState {
                handle_raw: 2,
                pos: Vector::new(0.0, 30000.0, 0.0),
                radius: 1500.0,
            },
        ];
        radio.step(&bodies, STEP_MS);
        let results = radio.take_results();
        // The reflector is at y=20000 and neither A's nor B's line of sight crosses it -> the reflected path should be reachable
        assert!(
            !results.is_empty(),
            "expected a reflected path to reach receiver, got none"
        );
        assert!(results[0].received_power > 0.0);
    }

    #[test]
    fn planet_blocks_direct_path_no_reflector_unreachable() {
        // The blocking planet is in the middle and there is no reflector -> it must be unreachable
        let mut radio = RadioWorld::new();
        radio.register_node(node(1, Vector::new(-8000.0, 0.0, 0.0)));
        radio.register_node(node(2, Vector::new(8000.0, 0.0, 0.0)));
        radio.submit_signal(signal(1, Vector::new(-8000.0, 0.0, 0.0)));

        let bodies = vec![reflector(1, Vector::ZERO, 4000.0)];
        radio.step(&bodies, STEP_MS);
        let results = radio.take_results();
        assert!(results.is_empty(), "blocked path must not reach");
    }

    #[test]
    fn sensitivity_filters_weak_signal() {
        let mut radio = RadioWorld::new();
        // 1000 m and 50 W: 1/d^2 = 1e-6 -> 5e-5 W, above the default sensitivity of 1e-15
        // But the sensitivity here is set to 1.0 W -> it should be filtered out
        let mut rx = node(2, Vector::new(1000.0, 0.0, 0.0));
        rx.sensitivity = 1.0;
        radio.register_node(node(1, Vector::ZERO));
        radio.register_node(rx);
        radio.submit_signal(signal(1, Vector::ZERO));

        radio.step(&[], STEP_MS);
        assert!(
            radio.take_results().is_empty(),
            "weak signal must be filtered"
        );
    }

    #[test]
    fn directional_beam_excludes_out_of_cone() {
        let mut radio = RadioWorld::new();
        let mut tx = node(1, Vector::ZERO);
        tx.tx_gain = 10.0;
        tx.beam_angle = 0.1; // about 5.7 deg, toward +X
        radio.register_node(tx);
        // The receiver is in the +Y direction, clearly outside the beam
        radio.register_node(node(2, Vector::new(0.0, 1000.0, 0.0)));
        let mut s = signal(1, Vector::ZERO);
        s.tx_gain = 10.0;
        s.beam_angle = 0.1;
        radio.submit_signal(s);

        radio.step(&[], STEP_MS);
        assert!(
            radio.take_results().is_empty(),
            "out-of-cone must not reach"
        );
    }

    #[test]
    fn doppler_shift_moves_frequency() {
        let mut radio = RadioWorld::new();
        radio.register_node(node(1, Vector::ZERO));
        let mut rx = node(2, Vector::new(1.0e7, 0.0, 0.0));
        rx.vel = Vector::new(3000.0, 0.0, 0.0); // flying toward the transmitter
        radio.register_node(rx);
        radio.submit_signal(signal(1, Vector::ZERO));

        // 1e7 m at vacuum c is about 34 ms; a 1 ms step is still short of the receiver.
        radio.step(&[], 100);
        let results = radio.take_results();
        assert_eq!(results.len(), 1);
        // v_rel = 3000 (moving toward the source counts positive -> higher frequency? the source is static and the receiver moves toward it, so v_rel = -3000)
        // Formula: f * (1 + v_rel/c). The receiver moves along -X -> v_rel = -3000 -> the frequency drops
        let f = results[0].received_frequency;
        assert!((f - 2.4e9).abs() > 1.0, "frequency should shift, got {f}");
    }

    #[test]
    fn wave_reaches_near_receiver_before_far_one() {
        // The front expands at the wave speed: the near end receives first, and "someone received it" does not destroy the wave, so the far end still receives it later
        let mut radio = RadioWorld::new();
        radio.register_node(node(1, Vector::ZERO));
        radio.register_node(node(2, Vector::new(1.0e11, 0.0, 0.0))); // near end, 0.67 AU
        radio.register_node(node(3, Vector::new(3.0e11, 0.0, 0.0))); // far end, 2 AU
        let mut s = signal(1, Vector::ZERO);
        s.energy = 1.0e10; // the far end is beyond 2 AU, so the energy must be large enough to pass the sensitivity test
        radio.submit_signal(s);

        // t=0: the front is still at the origin
        radio.step(&[], 0);
        assert!(radio.take_results().is_empty());

        // Light-time at the default vacuum speed: 1e11 m is ~334 s, 3e11 m is ~1001 s.
        // t = 400 s: the front is at ~1.2e11 m -> only the near end.
        radio.step(&[], 400_000);
        let near = radio.take_results();
        assert_eq!(near.len(), 1);
        assert_eq!(near[0].rx_node_id, 2);

        // t = 1100 s: the front is at ~3.3e11 m -> the far end is reached too
        radio.step(&[], 1_100_000);
        let far = radio.take_results();
        assert_eq!(far.len(), 1);
        assert_eq!(far[0].rx_node_id, 3);
        assert_eq!(
            radio.signal_count(),
            1,
            "someone receiving does not mean the wave is destroyed"
        );

        // One more step: neither end should receive it twice
        radio.step(&[], 1_200_000);
        assert!(radio.take_results().is_empty());
    }

    #[test]
    fn wave_delivers_each_node_once() {
        let mut radio = RadioWorld::new();
        radio.register_node(node(1, Vector::ZERO));
        radio.register_node(node(2, Vector::new(1000.0, 0.0, 0.0)));
        radio.submit_signal(signal(1, Vector::ZERO));

        // Delivered on the step when the front sweeps over it
        radio.step(&[], STEP_MS);
        assert_eq!(radio.take_results().len(), 1);

        // No further delivery afterwards
        radio.step(&[], STEP_MS * 2);
        assert!(radio.take_results().is_empty());
    }

    #[test]
    fn wave_dies_below_noise_floor() {
        // Retire once the strength falls below the background noise: range = sqrt(energy / noise floor)
        let mut radio = RadioWorld::new();
        radio.register_node(node(1, Vector::ZERO)); // Only the transmitter, nobody listens
        radio.submit_signal(signal(1, Vector::ZERO));

        let range = max_range(50.0);
        let inside_ms = (range * 0.5 / WAVE_SPEED * 1000.0) as u64;
        radio.step(&[], inside_ms);
        assert_eq!(
            radio.signal_count(),
            1,
            "it should still exist inside the range"
        );

        let outside_ms = (range * 1.001 / WAVE_SPEED * 1000.0) as u64 + 1;
        radio.step(&[], outside_ms);
        assert_eq!(
            radio.signal_count(),
            0,
            "it should be retired once outside the range"
        );
        assert!(radio.take_results().is_empty());
    }

    #[test]
    fn receiver_beam_rejects_signal_from_behind() {
        // The receiving antenna points along +X and the signal comes from -X (behind it) -> outside the receive cone, not received
        let mut radio = RadioWorld::new();
        radio.register_node(node(1, Vector::new(-1000.0, 0.0, 0.0)));
        let mut rx = node(2, Vector::ZERO);
        rx.dir = Vector::new(1.0, 0.0, 0.0);
        rx.rx_beam_angle = 0.2; // an 11 deg receive cone
        radio.register_node(rx);
        radio.submit_signal(signal(1, Vector::new(-1000.0, 0.0, 0.0)));

        radio.step(&[], STEP_MS);
        assert!(
            radio.take_results().is_empty(),
            "a signal from behind must not be received"
        );
    }

    #[test]
    fn receiver_beam_accepts_signal_from_front() {
        let mut radio = RadioWorld::new();
        radio.register_node(node(1, Vector::new(-1000.0, 0.0, 0.0)));
        let mut rx = node(2, Vector::ZERO);
        rx.dir = Vector::new(-1.0, 0.0, 0.0); // facing the incoming wave
        rx.rx_beam_angle = 0.2;
        radio.register_node(rx);
        radio.submit_signal(signal(1, Vector::new(-1000.0, 0.0, 0.0)));

        radio.step(&[], STEP_MS);
        let results = radio.take_results();
        assert_eq!(results.len(), 1);
        assert_eq!(results[0].rx_node_id, 2);
    }

    #[test]
    fn receiver_gain_tapers_with_angle() {
        // The receiving antenna points along -X with a 1 rad receive cone and coefficient 4: full gain head-on, lower off-axis, 0 outside the cone
        let mut rx = node(2, Vector::ZERO);
        rx.dir = Vector::new(-1.0, 0.0, 0.0);
        rx.rx_beam_angle = 1.0;
        rx.rx_gain = 4.0;

        let on = rx.rx_gain_factor(Vector::new(-100.0, 0.0, 0.0));
        assert!(
            (on - 4.0).abs() < 1e-9,
            "head-on should give the full coefficient, actually {on}"
        );
        // 45 deg off (0.785 rad, still inside the cone)
        let mid = rx.rx_gain_factor(Vector::new(-100.0, 100.0, 0.0));
        assert!(
            mid > 0.0 && mid < 4.0,
            "45 deg off should drop, actually {mid}"
        );
        // Directly behind (outside the cone)
        assert_eq!(
            rx.rx_gain_factor(Vector::new(100.0, 0.0, 0.0)),
            0.0,
            "outside the cone it must be 0"
        );

        // An omnidirectional antenna only has the coefficient
        let mut omni = node(3, Vector::ZERO);
        omni.rx_gain = 2.5;
        assert!((omni.rx_gain_factor(Vector::new(100.0, 0.0, 0.0)) - 2.5).abs() < 1e-9);
    }

    #[test]
    fn receiver_gain_scales_received_power() {
        // Same distance, same transmitter: the head-on receiver should get noticeably more power than the one 45 deg off
        let mut radio = RadioWorld::new();
        radio.register_node(node(1, Vector::ZERO));

        let mut on = node(2, Vector::new(1.0e5, 0.0, 0.0));
        on.dir = Vector::new(-1.0, 0.0, 0.0);
        on.rx_beam_angle = 1.0;
        on.rx_gain = 4.0;
        radio.register_node(on);

        // Same 1e5 distance (along the 45 deg direction), just not head-on
        let mut off = node(3, Vector::new(70710.678, 70710.678, 0.0));
        off.dir = Vector::new(-1.0, 0.0, 0.0);
        off.rx_beam_angle = 1.0;
        off.rx_gain = 4.0;
        radio.register_node(off);

        radio.submit_signal(signal(1, Vector::ZERO));
        radio.step(&[], STEP_MS);
        let results = radio.take_results();
        assert_eq!(
            results.len(),
            2,
            "both should be received inside their cones"
        );

        let on_power = results
            .iter()
            .find(|r| r.rx_node_id == 2)
            .unwrap()
            .received_power;
        let off_power = results
            .iter()
            .find(|r| r.rx_node_id == 3)
            .unwrap()
            .received_power;
        assert!(
            on_power > off_power * 2.0,
            "head-on must be far stronger than 45 deg off: {on_power} vs {off_power}"
        );
    }

    /// A celestial body off the line of sight (its centre 2.5 radii away from the line) must not block the direct path.
    #[test]
    fn planet_off_the_line_does_not_block() {
        let mut radio = RadioWorld::new();
        radio.register_node(node(1, Vector::new(-8000.0, 0.0, 0.0)));
        radio.register_node(node(2, Vector::new(8000.0, 0.0, 0.0)));
        radio.submit_signal(signal(1, Vector::new(-8000.0, 0.0, 0.0)));

        let bodies = vec![reflector(1, Vector::new(0.0, 10000.0, 0.0), 4000.0)];
        radio.step(&bodies, STEP_MS);
        let results = radio.take_results();
        assert_eq!(
            results.len(),
            1,
            "off the line of sight it must not count as occlusion"
        );
        assert_eq!(results[0].rx_node_id, 2);
    }

    /// A body behind the target must not block (the ray only looks for occluders on the A->B segment).
    #[test]
    fn planet_behind_receiver_does_not_block() {
        let mut radio = RadioWorld::new();
        radio.register_node(node(1, Vector::new(-8000.0, 0.0, 0.0)));
        radio.register_node(node(2, Vector::new(8000.0, 0.0, 0.0)));
        radio.submit_signal(signal(1, Vector::new(-8000.0, 0.0, 0.0)));

        let bodies = vec![reflector(1, Vector::new(30000.0, 0.0, 0.0), 4000.0)];
        radio.step(&bodies, STEP_MS);
        assert_eq!(
            radio.take_results().len(),
            1,
            "a body behind the receiver must not count as occlusion"
        );
    }

    /// A body behind the transmitter must not block.
    #[test]
    fn planet_behind_source_does_not_block() {
        let mut radio = RadioWorld::new();
        radio.register_node(node(1, Vector::new(-8000.0, 0.0, 0.0)));
        radio.register_node(node(2, Vector::new(8000.0, 0.0, 0.0)));
        radio.submit_signal(signal(1, Vector::new(-8000.0, 0.0, 0.0)));

        let bodies = vec![reflector(1, Vector::new(-30000.0, 0.0, 0.0), 4000.0)];
        radio.step(&bodies, STEP_MS);
        assert_eq!(
            radio.take_results().len(),
            1,
            "a body behind the transmitter must not count as occlusion"
        );
    }

    /// An antenna sitting on a planet's surface must not be blocked by its own planet (otherwise nothing could ever transmit from the ground).
    #[test]
    fn own_planet_does_not_block() {
        let mut radio = RadioWorld::new();
        // The receiver is on the sphere of radius 4000 and the transmitter is outside it, above the surface
        radio.register_node(node(1, Vector::new(0.0, 10000.0, 0.0)));
        radio.register_node(node(2, Vector::new(4000.0, 0.0, 0.0)));
        radio.submit_signal(signal(1, Vector::new(0.0, 10000.0, 0.0)));

        let bodies = vec![reflector(1, Vector::ZERO, 4000.0)];
        radio.step(&bodies, STEP_MS);
        let results = radio.take_results();
        assert_eq!(results.len(), 1, "its own planet must not block it");
        assert_eq!(results[0].rx_node_id, 2);
    }

    /// Reflection: the path is longer and pays a 0.8 attenuation, so the received power should be clearly below the direct path, yet still a valid delivery.
    #[test]
    fn reflection_is_weaker_than_direct_but_delivers() {
        let power_of = |blocked: bool| -> f64 {
            let mut radio = RadioWorld::new();
            radio.register_node(node(1, Vector::new(-8000.0, 0.0, 0.0)));
            radio.register_node(node(2, Vector::new(8000.0, 0.0, 0.0)));
            radio.submit_signal(signal(1, Vector::new(-8000.0, 0.0, 0.0)));
            let bodies = if blocked {
                vec![
                    reflector(1, Vector::ZERO, 4000.0),
                    reflector(2, Vector::new(0.0, 30000.0, 0.0), 1500.0),
                ]
            } else {
                Vec::new()
            };
            radio.step(&bodies, STEP_MS);
            radio
                .take_results()
                .iter()
                .map(|r| r.received_power)
                .fold(0.0, f64::max)
        };

        let direct = power_of(false);
        let reflected = power_of(true);
        assert!(direct > 0.0, "the direct path should be received");
        assert!(
            reflected > 0.0,
            "once blocked it should be received by reflection"
        );
        assert!(
            reflected < direct * 0.1,
            "the reflection should be clearly weaker: reflected={reflected} direct={direct}"
        );
    }

    /// The receiver is moving: the arrival schedule must be solved as "when does the front catch up with the receiver", not by dividing the distance at transmission time by the wave speed.
    #[test]
    fn schedule_accounts_for_receiver_motion() {
        // Wave speed 1e11 m/s, receiver 1e11 m away:
        // at rest -> arrives at 1 s; receding at half the wave speed -> it takes 2 s to catch up
        let run = |away_speed: f64| -> (bool, bool) {
            let mut radio = RadioWorld::new();
            radio.set_wave_speed(1.0e11);
            let mut tx = node(1, Vector::ZERO);
            tx.power = 1.0e10;
            radio.register_node(tx);
            let mut rx = node(2, Vector::new(1.0e11, 0.0, 0.0));
            rx.vel = Vector::new(away_speed, 0.0, 0.0); // receding from the transmitter
            radio.register_node(rx);
            let mut s = signal(1, Vector::ZERO);
            s.energy = 1.0e10;
            radio.submit_signal(s);

            radio.step(&[], 1000);
            let at_1s = !radio.take_results().is_empty();
            radio.step(&[], 2100);
            let at_2s = !radio.take_results().is_empty();
            (at_1s, at_2s)
        };

        assert_eq!(
            run(0.0),
            (true, false),
            "a stationary receiver gets it at 1 s"
        );
        assert_eq!(
            run(5.0e10),
            (false, true),
            "receding at half the wave speed, the catch-up takes until 2 s"
        );
    }

    /// The reflection pre-filter must not kill a reflection that "just barely" passes the threshold: it uses a lower bound on the path length, so it is only ever stricter than the real path.
    #[test]
    fn weak_reflection_survives_prefilter() {
        let hits = |energy: f64| -> usize {
            let mut radio = RadioWorld::new();
            radio.register_node(node(1, Vector::new(-8000.0, 0.0, 0.0)));
            radio.register_node(node(2, Vector::new(8000.0, 0.0, 0.0)));
            let mut s = signal(1, Vector::new(-8000.0, 0.0, 0.0));
            s.energy = energy;
            radio.submit_signal(s);
            let bodies = vec![
                reflector(1, Vector::ZERO, 4000.0),
                reflector(2, Vector::new(0.0, 30000.0, 0.0), 1500.0),
            ];
            radio.step(&bodies, STEP_MS);
            radio.take_results().len()
        };

        assert_eq!(
            hits(2.0e-5),
            1,
            "a reflection just above the threshold must not be killed by the pre-filter"
        );
        assert_eq!(
            hits(1.0e-6),
            0,
            "a reflection below the threshold should be dropped"
        );
    }

    /// With a directional transmitter, a body the beam cannot sweep must not be treated as a reflecting surface: omnidirectional reflects, a 30 deg cone does not.
    #[test]
    fn reflection_respects_tx_beam() {
        let hits = |directive: bool| -> usize {
            let mut radio = RadioWorld::new();
            let mut tx = node(1, Vector::new(-8000.0, 0.0, 0.0));
            let mut s = signal(1, Vector::new(-8000.0, 0.0, 0.0));
            if directive {
                tx.tx_gain = 10.0;
                tx.beam_angle = (30f64).to_radians();
                s.tx_gain = 10.0;
                s.beam_angle = (30f64).to_radians();
            }
            radio.register_node(tx);
            radio.register_node(node(2, Vector::new(8000.0, 0.0, 0.0)));
            radio.submit_signal(s);
            // The blocker is on the axis (inside the cone); the reflector is 75 deg off (outside the 30 deg cone, so the beam never sweeps it)
            let bodies = vec![
                reflector(1, Vector::ZERO, 4000.0),
                reflector(2, Vector::new(0.0, 30000.0, 0.0), 1500.0),
            ];
            radio.step(&bodies, STEP_MS);
            radio.take_results().len()
        };

        assert_eq!(
            hits(false),
            1,
            "omnidirectional: once blocked it is received by reflection"
        );
        assert_eq!(
            hits(true),
            0,
            "30 deg directional: the reflector is outside the beam and never swept"
        );
    }

    /// Benchmarks (not part of the regular suite):
    /// `cargo test --release -p mps-cosmos -- --ignored --nocapture radio_bench`
    #[test]
    #[ignore = "manually run benchmark"]
    fn radio_bench_100_tx_100_rx() {
        use std::time::Instant;

        const TX: u64 = 100;
        const RX: u64 = 100;
        const RUNS: u32 = 10;

        // 0 = no bodies, 1 = 3 bodies between transmitter and receiver, 2 = 30 deg directional with the candidate body outside the cone, 3 = candidate body at 1e13 m (reflection too weak)
        let cases: [&str; 4] = [
            "no bodies (all direct)",
            "3 bodies all in the way",
            "30 deg directional: candidate body outside the cone",
            "candidate body at 1e13 m (reflection too weak)",
        ];

        for (case, label) in cases.iter().enumerate() {
            let mut total_ms = 0.0f64;
            let mut idle_ms = 0.0f64;
            let mut submit_ms = 0.0f64;
            let mut results = 0usize;
            for _ in 0..RUNS {
                let mut radio = RadioWorld::new();
                for i in 0..TX {
                    let mut tx = node(i + 1, Vector::new(i as f64 * 1.0e6, 0.0, 0.0));
                    tx.power = 1.0e10;
                    if case == 2 {
                        tx.tx_gain = 10.0;
                        tx.beam_angle = (30f64).to_radians();
                    }
                    radio.register_node(tx);
                }
                for j in 0..RX {
                    // all lined up along the +X axis (inside the 30 deg cone in the directional scenario)
                    radio.register_node(node(j + 1000, Vector::new(j as f64 * 1.0e6, 1.0e5, 0.0)));
                }
                // the cost of transmitting (including building the analytic arrival schedule)
                let submit_start = Instant::now();
                for i in 0..TX {
                    let mut s = signal(i + 1, Vector::new(i as f64 * 1.0e6, 0.0, 0.0));
                    s.id = i + 1;
                    s.energy = 1.0e10;
                    if case == 2 {
                        s.tx_gain = 10.0;
                        s.beam_angle = (30f64).to_radians();
                    }
                    radio.submit_signal(s);
                }
                submit_ms += submit_start.elapsed().as_secs_f64() * 1000.0;

                let bodies: Vec<ReflectorState> = match case {
                    0 => Vec::new(),
                    1 => (0..3)
                        .map(|k| {
                            reflector(
                                k + 1,
                                Vector::new(5.0e7 + k as f64 * 2.0e7, 5.0e6, 0.0),
                                2.0e7,
                            )
                        })
                        .collect(),
                    2 => vec![
                        // the blocker is on the axis (inside the 30 deg cone) and the other two are 45 deg off (outside the cone, so they should be pre-filtered)
                        reflector(1, Vector::new(5.0e7, 0.0, 0.0), 2.0e7),
                        reflector(2, Vector::new(5.0e7, 5.0e7, 0.0), 2.0e7),
                        reflector(3, Vector::new(7.0e7, -5.0e7, 0.0), 2.0e7),
                    ],
                    _ => vec![
                        reflector(1, Vector::new(5.0e7, 0.0, 0.0), 2.0e7),
                        reflector(2, Vector::new(1.0e13, 0.0, 0.0), 2.0e7),
                        reflector(3, Vector::new(-1.0e13, 0.0, 0.0), 2.0e7),
                    ],
                };

                // Receivers sit near 1e8 m. At vacuum c that light-time is about 0.34 s, so 1 s has swept every one.
                let start = Instant::now();
                radio.step(&bodies, 1_000);
                total_ms += start.elapsed().as_secs_f64() * 1000.0;
                results = radio.take_results().len();

                // second step: everything has been swept, only the per-step upkeep of "the wave is still alive" remains
                let start = Instant::now();
                radio.step(&bodies, 2_000);
                idle_ms += start.elapsed().as_secs_f64() * 1000.0;
            }
            println!(
                "{label}: {TX} transmit x {RX} receive -> transmit table build {:.3} ms, first decision {:.3} ms ({} results), then {:.3} ms per step",
                submit_ms / RUNS as f64,
                total_ms / RUNS as f64,
                results,
                idle_ms / RUNS as f64,
            );
        }
    }

    #[test]
    fn wave_speed_is_settable() {
        // The default is vacuum c; an invalid value falls back to that default; an explicit speed is kept.
        let mut radio = RadioWorld::new();
        assert_eq!(radio.wave_speed(), 299_792_458.0);
        assert_eq!(radio.wave_speed(), WAVE_SPEED);
        radio.set_wave_speed(1.0e12);
        assert!((radio.wave_speed() - 1.0e12).abs() < 1.0);
        radio.set_wave_speed(f64::NAN);
        assert!(
            (radio.wave_speed() - WAVE_SPEED).abs() < 1.0,
            "an invalid value falls back to the default"
        );

        // At 1e11 m: with a wave speed of 1e11 m/s the arrival takes 1 s
        let mut slow = RadioWorld::new();
        slow.register_node(node(1, Vector::ZERO));
        slow.register_node(node(2, Vector::new(1.0e11, 0.0, 0.0)));
        let mut s = signal(1, Vector::ZERO);
        s.energy = 1.0e10;
        slow.submit_signal(s);
        slow.set_wave_speed(1.0e11);

        slow.step(&[], 100); // the front is only at 1e10 m
        assert!(
            slow.take_results().is_empty(),
            "with a slower wave it must not arrive yet"
        );
        slow.step(&[], 1200); // the front is at 1.2e11 m
        assert_eq!(slow.take_results().len(), 1);
    }
    // -- the following 3 cases were migrated from upstream (the mps-test radio mirror on origin/main),
    //    adapted to the local radio API: no tx_node_id, RadioNode carries rx_beam_angle,
    //    the wave-front propagation model (a delivery needs step advancement by STEP_MS), no fixed TTL constant. --

    #[test]
    fn registers_and_unregisters_nodes() {
        let mut world = RadioWorld::new();
        assert_eq!(world.node_count(), 0);
        assert_eq!(world.signal_count(), 0);
        assert_eq!(world.reflector_count(), 0);

        world.register_node(node(1, Vector::ZERO));
        world.register_node(node(2, Vector::new(100.0, 0.0, 0.0)));
        assert_eq!(world.node_count(), 2);

        // Re-registering the same id overwrites instead of duplicating.
        world.register_node(node(1, Vector::new(5.0, 0.0, 0.0)));
        assert_eq!(world.node_count(), 2);

        world.unregister_node(1);
        assert_eq!(world.node_count(), 1);
        assert_eq!(world.node_ids().collect::<Vec<_>>(), vec![2]);
    }

    #[test]
    fn delivers_signal_on_clear_line_of_sight() {
        let mut world = RadioWorld::new();
        world.register_node(node(1, Vector::ZERO));
        world.register_node(node(2, Vector::new(1000.0, 0.0, 0.0)));
        world.submit_signal(signal(1, Vector::ZERO));

        world.step(&[], STEP_MS);
        let results = world.take_results();
        assert_eq!(results.len(), 1);
        // The id generated by `signal(tx_id, pos)` is `tx_id * 100 + 1`.
        assert_eq!(results[0].signal_id, 101);
        assert_eq!(results[0].rx_node_id, 2);
        assert!((results[0].received_frequency - 2.4e9).abs() < 1.0e-6);
        assert!(results[0].received_power > 0.0);
        // Local model: finishing the schedule does not end things; the signal leaves the active pool when the front decay cleans it up on a later step.
        // 50 W dies near 7.07e12 m; at vacuum c that is about 2.36e7 s.
        world.step(&[], 30_000_000_000);
        assert!(world.take_results().is_empty());
        assert_eq!(world.signal_count(), 0);
    }

    #[test]
    fn reflector_between_nodes_blocks_direct_path() {
        let mut world = RadioWorld::new();
        world.register_node(node(1, Vector::ZERO));
        world.register_node(node(2, Vector::new(1000.0, 0.0, 0.0)));
        // A planet-sized reflector sits exactly between the two nodes.
        let bodies = [ReflectorState {
            handle_raw: 10,
            pos: Vector::new(500.0, 0.0, 0.0),
            radius: 100.0,
        }];
        world.submit_signal(signal(1, Vector::ZERO));

        world.step(&bodies, STEP_MS);
        // There is no third body to reflect off -> no delivery this round, so the signal stays in the active pool.
        assert!(world.take_results().is_empty());
        assert_eq!(world.signal_count(), 1);

        // Once the front decays below the noise floor the signal is cleaned up.
        // 50 W dies near 7.07e12 m; at vacuum c that is about 2.36e7 s.
        world.step(&bodies, 30_000_000_000);
        assert!(world.take_results().is_empty());
        assert_eq!(world.signal_count(), 0);
    }

    /// `CosmosWorld::radio_step` advances from the simulation timestamp, not the wall clock.
    /// The same timestamp twice does not move the front; one simulated second moves it by `c`.
    #[test]
    fn radio_step_follows_simulation_time_not_wall_clock() {
        let mut world = CosmosWorld::new(CosmosWorldConfig::default());
        world.enable_radio();
        let c = world.radio_wave_speed();
        assert!(
            (c - WAVE_SPEED).abs() < 1.0,
            "default wave speed stays vacuum c"
        );

        let mut tx = node(1, Vector::ZERO);
        tx.power = 1.0e20;
        let mut rx = node(2, Vector::new(c, 0.0, 0.0));
        rx.sensitivity = 1.0e-30;
        world.radio_register_node(tx);
        world.radio_register_node(rx);

        let mut emitted = signal(1, Vector::ZERO);
        emitted.energy = 1.0e20;
        emitted.birth_ms = 0;
        world.radio_submit_signal(emitted);

        // t = 0, twice: the front is still at the origin, so the receiver one light-second away hears nothing,
        // and repeating the same instant does not invent progress.
        world.set_timestamp(0);
        world.radio_step();
        assert!(
            world.radio_take_results().is_empty(),
            "at t = 0 the front has not left the origin"
        );
        world.radio_step();
        assert!(
            world.radio_take_results().is_empty(),
            "a second step at the same simulation time must not advance the wave"
        );

        // t = 1 s. The schedule stores ceil(catch_time * 1000) ms, and 1000.0 * 1.0 is
        // 1000.0000000000001 in f64, so the due instant is 1001 ms. 1_001_000 µs is that instant;
        // `radio_step` converts the world's own timestamp with `seconds_from_micros`.
        world.set_timestamp(1_001_000);
        let front_m = world.time_seconds() * c;
        assert!(
            (front_m - c).abs() < c * 1.0e-3,
            "one simulated second moves the front by about {c} m, got {front_m}"
        );
        world.radio_step();
        let heard = world.radio_take_results();
        assert_eq!(
            heard.len(),
            1,
            "one simulated second at c covers ~2.998e8 m"
        );
        assert_eq!(heard[0].rx_node_id, 2);
        assert!(heard[0].received_power > 0.0);
    }
}
