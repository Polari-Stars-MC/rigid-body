//! `mps_cosmos::integrator` tests -- migrated from `crates/mps-cosmos/src/integrator.rs`.
//!
//! velocity-Verlet advancing a full revolution under **point-mass central gravity** should nearly close. An n-body source
//! (point-mass mutual gravity, `-GM*r_hat/r^2`, bypassing the ellipsoid/J2 branches of `celestial_acceleration`)
//! acts as the central gravity, verifying Verlet's own phase accuracy directly and removing gravity-model error.

#[cfg(test)]
use mps_cosmos::bodies::satellite_builder;
#[cfg(test)]
use mps_cosmos::gravity::{MassPoint, NBodySource, gm_from_mass};
#[cfg(test)]
use mps_cosmos::integrator::{
    AccelContext, snapshot_source_positions, total_acceleration, verlet_step,
};
#[cfg(test)]
use mps_cosmos::offset::{Offset, Position};
#[cfg(test)]
use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};
#[cfg(test)]
use mps_formula::spaceflight::kepler_period;
#[cfg(test)]
use rapier3d::prelude::{RigidBodyHandle, RigidBodySet, Rotation, Vector};

#[test]
fn verlet_circle_orbit_closes_tight() {
    let earth = get_celestial_body(CelestialBodyId::Earth);
    let gm = earth.gm;
    let r = 7_000_000.0_f64;
    let v = (gm / r).sqrt();
    let period = kepler_period(gm, r).expect("period");
    let dt = 1.0;
    let steps = (period / dt).round() as u32;

    // Use a fixed rigid body as the "fake Earth" n-body source (point-mass mutual gravity).
    let mut bodies = RigidBodySet::new();
    let earth_hdl = bodies.insert(
        satellite_builder(5.972e24, Vector::ZERO, Vector::ZERO, 1.0)
            .lock_translations()
            .build(),
    );
    let sat_hdl = bodies.insert(
        satellite_builder(
            1000.0,
            Vector::new(r, 0.0, 0.0),
            Vector::new(0.0, v, 0.0),
            1.0,
        )
        .build(),
    );
    let n_body_sources = vec![NBodySource::monopole(earth_hdl, gm_from_mass(5.972e24))];

    // ctx: no celestials, just one point-mass n-body source.
    let src_pos = snapshot_source_positions(&bodies, &n_body_sources);
    // A pure monopole source (no points) does not read rotation; fill with an identity slice.
    let src_rot: Vec<Rotation> = (0..bodies.len()).map(|_| Rotation::IDENTITY).collect();
    let ctx = AccelContext {
        celestials: &[],
        n_body_sources: &n_body_sources,
        source_positions: &src_pos,
        source_rotations: &src_rot,
        source_pos_gm: &[],
        softening_sq: 0.0,
        central_body: None,
        sun_position: Vector::ZERO,
        relativistic: mps_cosmos::world::RelativisticCorrection::None,
        has_irregular_sources: true,
        nb_parallel: false, // serial main-path reference (routing equivalence is covered by the nb_parallel_routing_bit_identical unit test)
        ff_simd: mps_cosmos::integrator::ff_simd_enabled(),
        frame_origin: Offset::ZERO,
        frame_angular_velocity: Vector::ZERO,
        celestial_positions: None,
        frame_positions: None,
        space_weather: None,
        atmosphere_model: None,
    };

    let mut a = total_acceleration(
        Position::from_vector(bodies.get(sat_hdl).unwrap().translation()),
        bodies.get(sat_hdl).unwrap().linvel(),
        1000.0,
        sat_hdl,
        &ctx,
        None,
    );
    for _ in 0..steps {
        let body = bodies.get_mut(sat_hdl).unwrap();
        verlet_step(body, a, &ctx, 1000.0, sat_hdl, None, dt);
        // The source position snapshot does not change within a substep (the Earth is locked), so the ctx can be reused.
        a = total_acceleration(
            Position::from_vector(bodies.get(sat_hdl).unwrap().translation()),
            bodies.get(sat_hdl).unwrap().linvel(),
            1000.0,
            sat_hdl,
            &ctx,
            None,
        );
    }

    let body = bodies.get(sat_hdl).unwrap();
    let off = (body.translation() - Vector::new(r, 0.0, 0.0)).length();
    // Verlet (2nd order) + 1s step + pure central gravity closes a revolution to ~3.6km (phase error O(dt^2*omega*T)).
    // Allow 0.1% of r as headroom (7000km -> 7km).
    assert!(
        off / r < 1e-3,
        "Verlet one-revolution offset {off} too large (>0.1% r), pos={:?}",
        body.translation()
    );
    // Also verify that energy is nearly conserved (no drift) -- Verlet should show no systematic energy gain or loss.
    let e0 = 0.5 * v * v - gm / r;
    let final_v = body.linvel().length();
    let final_r = body.translation().length();
    let e1 = 0.5 * final_v * final_v - gm / final_r;
    assert!(
        (e1 - e0).abs() / e0.abs() < 1e-3,
        "Verlet one-revolution energy drift {e1} vs {e0}"
    );
}

/// D (B3) lock-down: the parallel reduction `n_body_acceleration_reduce` must be **bit-identical** to the n-body part of the serial
/// `total_acceleration`.
///
/// Correctness argument (not eyeballing): f64 addition is not associative, so the parallel reduction **must not** do "accumulate inside a
/// block and then merge". This implementation only parallelises "compute each source's contribution independently" (a pure function of
/// position, with no cross-source floating-point work, bit-identical to per-source serial evaluation), then strictly left-folds `((c0+c1)+c2)+...`
/// single-threaded in source order -- **exactly the same** fold order as the serial main path of `total_acceleration` -> the two are bit-identical.
///
/// Verification: build n-body sources with M from 1 to 512 (covering "own source excluded", "zero-gm source", "near-field
/// irregular mass distribution source" and other edges), then compare the accelerations the two functions return for the satellite at
/// several positions -- all three components must be **fully equal** (bit for bit), tolerance 0 (bit-identical, not approximate).
#[test]
fn inner_m_loop_ordered_parallel_bit_identical() {
    use mps_cosmos::integrator::n_body_acceleration_reduce;

    let sat_hdl = RigidBodyHandle::from_raw_parts(0, 0); // placeholder handle, used to exclude the satellite itself
    let probe_positions = [
        Vector::new(7.0e6, 0.0, 0.0),
        Vector::new(0.0, 1.3e7, -2.1e6),
        Vector::new(-4.0e6, 5.0e6, 9.0e6),
        Vector::new(3.3e6, -7.7e6, 1.1e6),
    ];

    // Several counts of real sources `real_m` (covering the M_PARALLEL_MIN=8 threshold boundary and a huge M).
    // Plus 2 "edge sources": itself (excluded) + zero gm, so sources = real_m + 2 overall.
    for &real_m in &[0usize, 1, 7, 8, 16, 64, 256, 512] {
        let mut sources: Vec<NBodySource> = Vec::with_capacity(real_m + 2);
        sources.push(NBodySource::monopole(sat_hdl, 5.972e24)); // the excluded one
        sources.push(NBodySource::monopole(
            RigidBodyHandle::from_raw_parts(999, 0),
            0.0,
        )); // zero gm
        let total = real_m + 2;
        // Take arena idx 1000+i for the real source handles (offset from the `positions` capacity to mimic a real
        // arena layout); `source_positions` must cover the largest arena idx, otherwise the irregular
        // path `source_positions[src_idx]` goes out of bounds (in real code its capacity is bodies.len()).
        let pos_cap = 1000 + real_m + 2;
        let mut positions: Vec<Vector> = vec![Vector::ZERO; pos_cap];
        let mut pos_gm_full = vec![(Vector::ZERO, 0.0); total];
        pos_gm_full[0] = (Vector::ZERO, 5.972e24);
        pos_gm_full[1] = (Vector::ZERO, 0.0);
        let mut rng = 0x9e3779b97f4a7c15u64 ^ (real_m as u64).wrapping_mul(0x100000001b3);
        for i in 0..real_m {
            rng = rng
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            let a = (rng & 0xffff) as f64 * 2.0 * std::f64::consts::PI / 65535.0;
            rng = rng
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            let b = ((rng >> 16) & 0xffff) as f64 * std::f64::consts::PI / 65535.0;
            let rad = 1.0e7 + ((rng >> 32) & 0xffff) as f64 * 5.0e6;
            let p = Vector::new(
                rad * b.sin() * a.cos(),
                rad * b.cos(),
                rad * b.sin() * a.sin(),
            );
            let h = RigidBodyHandle::from_raw_parts(1000 + i as u32, 0);
            let gm = 1.0e20 + (i as f64) * 1.0e15;
            sources.push(NBodySource::monopole(h, gm));
            let idx = 2 + i;
            positions[1000 + i] = p; // the irregular path reads by handle arena idx
            pos_gm_full[idx] = (p, gm); // the monopole path reads by seq
        }
        let rots: Vec<Rotation> = (0..pos_cap).map(|_| Rotation::IDENTITY).collect();

        // All-monopole path (has_irregular_sources=false, reading the source_pos_gm SOA).
        let ctx_mono = AccelContext {
            celestials: &[],
            n_body_sources: &sources,
            source_positions: &positions,
            source_rotations: &rots,
            source_pos_gm: &pos_gm_full,
            softening_sq: 0.0,
            central_body: None,
            sun_position: Vector::ZERO,
            relativistic: mps_cosmos::world::RelativisticCorrection::None,
            has_irregular_sources: false,
            nb_parallel: false, // serial main-path reference (routing equivalence is covered by the nb_parallel_routing_bit_identical unit test)
            ff_simd: mps_cosmos::integrator::ff_simd_enabled(),
            frame_origin: Offset::ZERO,
            frame_angular_velocity: Vector::ZERO,
            celestial_positions: None,
            frame_positions: None,
            space_weather: None,
            atmosphere_model: None,
        };
        for &pos in &probe_positions {
            let serial = total_acceleration(
                Position::from_vector(pos),
                Vector::ZERO,
                1000.0,
                sat_hdl,
                &ctx_mono,
                None,
            );
            let parallel =
                n_body_acceleration_reduce(Position::from_vector(pos), sat_hdl, &ctx_mono);
            assert_eq!(
                serial, parallel,
                "monopole: real_m={real_m} parallel reduction is not bit-identical to serial, serial={serial:?} parallel={parallel:?}"
            );
        }

        // Irregular mass distribution path (has_irregular_sources=true, reading source_positions).
        // Give the 2nd real source a set of near-field points and put the satellite inside its near-field threshold to fire the point-mass sum branch.
        if real_m >= 1 {
            let near_idx = 2; // sources[2] is the first real source
            let near_src_h = sources[near_idx].handle;
            let near_pos = positions[near_idx];
            sources[near_idx] = NBodySource::irregular(
                near_src_h,
                1.0e20,
                vec![
                    MassPoint {
                        local_offset: Vector::new(1.0e5, 0.0, 0.0),
                        gm: 3.0e19,
                    },
                    MassPoint {
                        local_offset: Vector::new(0.0, 1.0e5, 0.0),
                        gm: 3.0e19,
                    },
                    MassPoint {
                        local_offset: Vector::new(0.0, 0.0, 1.0e5),
                        gm: 4.0e19,
                    },
                ],
                1.0e4, // bounding_radius -> near-field threshold 8e4, the satellite must be inside it
            );
            let ctx_irr = AccelContext {
                celestials: &[],
                n_body_sources: &sources,
                source_positions: &positions,
                source_rotations: &rots,
                source_pos_gm: &pos_gm_full,
                softening_sq: 0.0,
                central_body: None,
                sun_position: Vector::ZERO,
                relativistic: mps_cosmos::world::RelativisticCorrection::None,
                has_irregular_sources: true,
                nb_parallel: false, // serial main-path reference (routing equivalence is covered by the nb_parallel_routing_bit_identical unit test)
                ff_simd: mps_cosmos::integrator::ff_simd_enabled(),
                frame_origin: Offset::ZERO,
                frame_angular_velocity: Vector::ZERO,
                celestial_positions: None,
                frame_positions: None,
                space_weather: None,
                atmosphere_model: None,
            };
            // Place the satellite inside near_src's near-field threshold (dist < 8e4) to fire the points sum branch.
            let probe_irr = near_pos + Vector::new(1.0e3, 0.0, 0.0);
            let serial = total_acceleration(
                Position::from_vector(probe_irr),
                Vector::ZERO,
                1000.0,
                sat_hdl,
                &ctx_irr,
                None,
            );
            let parallel =
                n_body_acceleration_reduce(Position::from_vector(probe_irr), sat_hdl, &ctx_irr);
            assert_eq!(
                serial, parallel,
                "irregular: real_m={real_m} near-field parallel reduction is not bit-identical to serial, serial={serial:?} parallel={parallel:?}"
            );
        }
    }
}

/// F (C2 revival, bit-identical SIMD) lock-down: the 4-lane SIMD far field `far_field_monopole_simd`
/// must be bit-identical to the per-source scalar loop of `total_acceleration` (all components equal, 0 tolerance).
///
/// Coverage: M=0..512 across several counts, the all-monopole path (SOA reads) + a near-field irregular source (the whole group falls
/// back to scalar), including the excluded / zero-gm edges. The SIMD version uses a **scalar sqrt + lane-wise mul/div + a per-lane left
/// fold in source order**, exactly matching the serial summation order -> bit-identical and independent of AVX scheduling.
#[test]
fn far_field_simd_bit_identical_with_serial_scalar_loop() {
    use mps_cosmos::integrator::far_field_monopole_simd;

    let sat_hdl = RigidBodyHandle::from_raw_parts(0, 0);
    let probe_positions = [
        Vector::new(7.0e6, 0.0, 0.0),
        Vector::new(0.0, 1.3e7, -2.1e6),
        Vector::new(-4.0e6, 5.0e6, 9.0e6),
        Vector::new(3.3e6, -7.7e6, 1.1e6),
    ];

    for &real_m in &[0usize, 1, 7, 8, 16, 64, 256, 512] {
        // Take arena idx 1000+i for the real source handles, mimicking a real arena layout.
        let pos_cap = 1000 + real_m + 2;
        let mut sources: Vec<NBodySource> = Vec::with_capacity(real_m + 2);
        sources.push(NBodySource::monopole(sat_hdl, 5.972e24)); // the excluded one
        sources.push(NBodySource::monopole(
            RigidBodyHandle::from_raw_parts(999, 0),
            0.0,
        )); // zero gm
        let total = real_m + 2;
        let mut positions: Vec<Vector> = vec![Vector::ZERO; pos_cap];
        let mut pos_gm_full = vec![(Vector::ZERO, 0.0); total];
        pos_gm_full[0] = (Vector::ZERO, 5.972e24);
        pos_gm_full[1] = (Vector::ZERO, 0.0);
        let mut rng = 0x9e3779b97f4a7c15u64 ^ (real_m as u64).wrapping_mul(0x100000001b3);
        for i in 0..real_m {
            rng = rng
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            let a = (rng & 0xffff) as f64 * 2.0 * std::f64::consts::PI / 65535.0;
            rng = rng
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            let b = ((rng >> 16) & 0xffff) as f64 * std::f64::consts::PI / 65535.0;
            let rad = 1.0e7 + ((rng >> 32) & 0xffff) as f64 * 5.0e6;
            let p = Vector::new(
                rad * b.sin() * a.cos(),
                rad * b.cos(),
                rad * b.sin() * a.sin(),
            );
            let h = RigidBodyHandle::from_raw_parts(1000 + i as u32, 0);
            let gm = 1.0e20 + (i as f64) * 1.0e15;
            sources.push(NBodySource::monopole(h, gm));
            positions[1000 + i] = p;
            pos_gm_full[2 + i] = (p, gm);
        }
        let rots: Vec<Rotation> = (0..pos_cap).map(|_| Rotation::IDENTITY).collect();

        let ctx_mono = AccelContext {
            celestials: &[],
            n_body_sources: &sources,
            source_positions: &positions,
            source_rotations: &rots,
            source_pos_gm: &pos_gm_full,
            softening_sq: 0.0,
            central_body: None,
            sun_position: Vector::ZERO,
            relativistic: mps_cosmos::world::RelativisticCorrection::None,
            has_irregular_sources: false,
            nb_parallel: false, // serial main-path reference (routing equivalence is covered by the nb_parallel_routing_bit_identical unit test)
            ff_simd: mps_cosmos::integrator::ff_simd_enabled(),
            frame_origin: Offset::ZERO,
            frame_angular_velocity: Vector::ZERO,
            celestial_positions: None,
            frame_positions: None,
            space_weather: None,
            atmosphere_model: None,
        };
        for &pos in &probe_positions {
            let serial = total_acceleration(
                Position::from_vector(pos),
                Vector::ZERO,
                1000.0,
                sat_hdl,
                &ctx_mono,
                None,
            );
            let simd = far_field_monopole_simd(Position::from_vector(pos), sat_hdl, &ctx_mono);
            assert_eq!(
                serial, simd,
                "F monopole: real_m={real_m} SIMD is not bit-identical to scalar, serial={serial:?} simd={simd:?}"
            );
        }

        // Irregular near-field source (the whole group falls back to scalar): the SIMD path falls back for a tuple with points and must still agree.
        if real_m >= 1 {
            let near_idx = 2;
            let near_pos = positions[near_idx];
            sources[near_idx] = NBodySource::irregular(
                sources[near_idx].handle,
                1.0e20,
                vec![
                    MassPoint {
                        local_offset: Vector::new(1.0e5, 0.0, 0.0),
                        gm: 3.0e19,
                    },
                    MassPoint {
                        local_offset: Vector::new(0.0, 1.0e5, 0.0),
                        gm: 3.0e19,
                    },
                    MassPoint {
                        local_offset: Vector::new(0.0, 0.0, 1.0e5),
                        gm: 4.0e19,
                    },
                ],
                1.0e4,
            );
            let ctx_irr = AccelContext {
                celestials: &[],
                n_body_sources: &sources,
                source_positions: &positions,
                source_rotations: &rots,
                source_pos_gm: &pos_gm_full,
                softening_sq: 0.0,
                central_body: None,
                sun_position: Vector::ZERO,
                relativistic: mps_cosmos::world::RelativisticCorrection::None,
                has_irregular_sources: true,
                nb_parallel: false, // serial main-path reference (routing equivalence is covered by the nb_parallel_routing_bit_identical unit test)
                ff_simd: mps_cosmos::integrator::ff_simd_enabled(),
                frame_origin: Offset::ZERO,
                frame_angular_velocity: Vector::ZERO,
                celestial_positions: None,
                frame_positions: None,
                space_weather: None,
                atmosphere_model: None,
            };
            let probe_irr = near_pos + Vector::new(1.0e3, 0.0, 0.0);
            let serial = total_acceleration(
                Position::from_vector(probe_irr),
                Vector::ZERO,
                1000.0,
                sat_hdl,
                &ctx_irr,
                None,
            );
            let simd = far_field_monopole_simd(Position::from_vector(probe_irr), sat_hdl, &ctx_irr);
            assert_eq!(
                serial, simd,
                "F irregular: real_m={real_m} SIMD is not bit-identical to scalar, serial={serial:?} simd={simd:?}"
            );
        }
    }
}

/// F routing lock-down: build two `AccelContext`s with "identical data, only the `ff_simd` switch differs"
/// and run them through the serial main path and the 4-lane SIMD path (`COSMOS_FARFIELD_SIMD=1`) of `total_acceleration`;
/// the two outputs must be bit-identical. The switch is evaluated when the ctx is built (the env is cached into the ctx, see the side
/// finding in section 11), so the env is no longer flipped inside the process -- semantically equivalent and clearer.
#[test]
fn far_field_simd_env_gate_routes_bit_identical() {
    let sat_hdl = RigidBodyHandle::from_raw_parts(0, 0);
    let real_m = 256usize;
    let pos_cap = 1000 + real_m + 2;
    let mut sources: Vec<NBodySource> = Vec::with_capacity(real_m + 2);
    sources.push(NBodySource::monopole(sat_hdl, 5.972e24));
    sources.push(NBodySource::monopole(
        RigidBodyHandle::from_raw_parts(999, 0),
        0.0,
    ));
    let total = real_m + 2;
    let mut positions: Vec<Vector> = vec![Vector::ZERO; pos_cap];
    let mut pos_gm_full = vec![(Vector::ZERO, 0.0); total];
    pos_gm_full[0] = (Vector::ZERO, 5.972e24);
    pos_gm_full[1] = (Vector::ZERO, 0.0);
    let mut rng = 0x1234567890abcdefu64;
    for i in 0..real_m {
        rng = rng
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        let a = (rng & 0xffff) as f64 * 2.0 * std::f64::consts::PI / 65535.0;
        rng = rng
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        let b = ((rng >> 16) & 0xffff) as f64 * std::f64::consts::PI / 65535.0;
        let rad = 1.0e7 + ((rng >> 32) & 0xffff) as f64 * 5.0e6;
        let p = Vector::new(
            rad * b.sin() * a.cos(),
            rad * b.cos(),
            rad * b.sin() * a.sin(),
        );
        let h = RigidBodyHandle::from_raw_parts(1000 + i as u32, 0);
        let gm = 1.0e20 + (i as f64) * 1.0e15;
        sources.push(NBodySource::monopole(h, gm));
        positions[1000 + i] = p;
        pos_gm_full[2 + i] = (p, gm);
    }
    let rots: Vec<Rotation> = (0..pos_cap).map(|_| Rotation::IDENTITY).collect();
    // Build two ctxs with "identical data, only the ff_simd switch differs": the original test flipped the env mid-run to switch
    // between the serial and SIMD paths; it now evaluates once when the ctx is built (the env is cached into the ctx, see the side
    // finding in section 11), so the two ctxs correspond to the serial main path and F's 4-lane SIMD path and the outputs must be bit-identical.
    let ctx_serial = AccelContext {
        celestials: &[],
        n_body_sources: &sources,
        source_positions: &positions,
        source_rotations: &rots,
        source_pos_gm: &pos_gm_full,
        softening_sq: 0.0,
        central_body: None,
        sun_position: Vector::ZERO,
        relativistic: mps_cosmos::world::RelativisticCorrection::None,
        has_irregular_sources: false,
        nb_parallel: false,
        ff_simd: false,
        frame_origin: Offset::ZERO,
        frame_angular_velocity: Vector::ZERO,
        celestial_positions: None,
        frame_positions: None,
        space_weather: None,
        atmosphere_model: None,
    };
    let ctx_simd = AccelContext {
        celestials: &[],
        n_body_sources: &sources,
        source_positions: &positions,
        source_rotations: &rots,
        source_pos_gm: &pos_gm_full,
        softening_sq: 0.0,
        central_body: None,
        sun_position: Vector::ZERO,
        relativistic: mps_cosmos::world::RelativisticCorrection::None,
        has_irregular_sources: false,
        nb_parallel: false,
        ff_simd: true,
        frame_origin: Offset::ZERO,
        frame_angular_velocity: Vector::ZERO,
        celestial_positions: None,
        frame_positions: None,
        space_weather: None,
        atmosphere_model: None,
    };
    let probe = Vector::new(7.0e6, -2.0e6, 3.5e6);

    let serial = total_acceleration(
        Position::from_vector(probe),
        Vector::ZERO,
        1000.0,
        sat_hdl,
        &ctx_serial,
        None,
    );
    let simd = total_acceleration(
        Position::from_vector(probe),
        Vector::ZERO,
        1000.0,
        sat_hdl,
        &ctx_simd,
        None,
    );
    assert_eq!(
        serial, simd,
        "F routing: COSMOS_FARFIELD_SIMD=1 is not bit-identical to serial, serial={serial:?} simd={simd:?}"
    );
}

/// lock-down: for `dsq<1.0` (including coincident bodies at dsq==0) the SIMD far field must be bit-identical to the serial
/// `continue` and must not produce NaN/Inf. This is the regression guard for the real divide-by-zero bug fixed on 2026-08-20 (P1):
/// the original 4-lane block computed `gm/(dist_sq*dist)` and only then masked, so dsq==0 gave Inf*0=NaN, whereas the serial
/// version `continue`s early and never divides, so it was safe. The original F lock-down used small-scale random points (min distance
/// >> 1) and never fired it; this test deliberately plants coincident / close bodies to force that branch.
#[test]
fn far_field_simd_close_body_no_nan_bit_identical() {
    use mps_cosmos::integrator::far_field_monopole_simd;
    let sat_hdl = RigidBodyHandle::from_raw_parts(0, 0);
    // 4 sources: idx0 = the excluded one (itself); idx1 normal; idx2 coincident with idx1 (dsq==0); idx3 close to idx1 (dsq<1).
    let sources: Vec<NBodySource> = vec![
        NBodySource::monopole(sat_hdl, 5.972e24),
        NBodySource::monopole(RigidBodyHandle::from_raw_parts(1, 0), 1.0e20),
        NBodySource::monopole(RigidBodyHandle::from_raw_parts(2, 0), 1.0e20),
        NBodySource::monopole(RigidBodyHandle::from_raw_parts(3, 0), 1.0e20),
    ];
    let positions: Vec<Vector> = vec![
        Vector::new(0.0, 0.0, 0.0),
        Vector::new(10.0, 0.0, 0.0),
        Vector::new(10.0, 0.0, 0.0), // coincident with idx1
        Vector::new(10.3, 0.0, 0.0), // close to idx1 (d=0.3, dsq=0.09<1)
    ];
    let gms = [5.972e24, 1.0e20, 1.0e20, 1.0e20];
    let pos_gm: Vec<(Vector, f64)> = positions
        .iter()
        .zip(gms.iter())
        .map(|(p, &g)| (*p, g))
        .collect();
    let rots: Vec<Rotation> = (0..4).map(|_| Rotation::IDENTITY).collect();
    let ctx = AccelContext {
        celestials: &[],
        n_body_sources: &sources,
        source_positions: &positions,
        source_rotations: &rots,
        source_pos_gm: &pos_gm,
        softening_sq: 0.0,
        central_body: None,
        sun_position: Vector::ZERO,
        relativistic: mps_cosmos::world::RelativisticCorrection::None,
        has_irregular_sources: false,
        nb_parallel: false,
        ff_simd: true,
        frame_origin: Offset::ZERO,
        frame_angular_velocity: Vector::ZERO,
        celestial_positions: None,
        frame_positions: None,
        space_weather: None,
        atmosphere_model: None,
    };
    let probe = Vector::new(10.0, 0.0, 0.0); // coincident with idx1/idx2, 0.3 from idx3
    let serial = total_acceleration(
        Position::from_vector(probe),
        Vector::ZERO,
        5.972e24,
        sat_hdl,
        &ctx,
        None,
    );
    let simd = far_field_monopole_simd(Position::from_vector(probe), sat_hdl, &ctx);
    assert!(
        serial.x.is_finite() && serial.y.is_finite() && serial.z.is_finite(),
        "serial close body produced NaN {serial:?}"
    );
    assert!(
        simd.x.is_finite() && simd.y.is_finite() && simd.z.is_finite(),
        "SIMD close body produced NaN {simd:?} (divide-by-zero bug regression)"
    );
    assert_eq!(
        serial, simd,
        "SIMD close body dsq<1 is not bit-identical to serial, serial={serial:?} simd={simd:?}"
    );
}

/// ad-hoc performance profiling (ignored by default; run manually with `--ignored --nocapture`): quantifies the measured speedup of P1
/// (SIMD far field on by default) on the large-M monopole far-field hot path. It isolates the far-field path of `total_acceleration`
/// and compares ns/call for `ff_simd=true` (default) vs `ff_simd=false` (serial). For H measurements only; it changes no behaviour.
#[test]
#[ignore]
fn bench_far_field_simd_speedup_ignore() {
    use std::hint::black_box;
    use std::time::Instant;
    let sat_hdl = RigidBodyHandle::from_raw_parts(0, 0);
    for &m in &[256usize, 1024, 4096] {
        let mut sources: Vec<NBodySource> = Vec::with_capacity(m + 1);
        sources.push(NBodySource::monopole(sat_hdl, 5.972e24));
        let cap = 1000 + m;
        let mut positions: Vec<Vector> = vec![Vector::ZERO; cap];
        let mut pos_gm: Vec<(Vector, f64)> = Vec::with_capacity(m + 1);
        pos_gm.push((Vector::ZERO, 5.972e24));
        let mut rng = 0x9e37_79b9_7f4a_7c15u64;
        for i in 0..m {
            rng = rng
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            let a = (rng & 0xffff) as f64 * 2.0 * std::f64::consts::PI / 65535.0;
            rng = rng
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            let b = ((rng >> 16) & 0xffff) as f64 * std::f64::consts::PI / 65535.0;
            let rad = 1.0e7 + ((rng >> 32) & 0xffff) as f64 * 1.0e6;
            let p = Vector::new(
                rad * b.sin() * a.cos(),
                rad * b.cos(),
                rad * b.sin() * a.sin(),
            );
            let h = RigidBodyHandle::from_raw_parts(1000 + i as u32, 0);
            let gm = 1.0e20 + (i as f64) * 1.0e15;
            sources.push(NBodySource::monopole(h, gm));
            positions[1000 + i] = p;
            pos_gm.push((p, gm));
        }
        let rots: Vec<Rotation> = (0..cap).map(|_| Rotation::IDENTITY).collect();
        let mk = |ff: bool| AccelContext {
            celestials: &[],
            n_body_sources: &sources,
            source_positions: &positions,
            source_rotations: &rots,
            source_pos_gm: &pos_gm,
            softening_sq: 0.0,
            central_body: None,
            sun_position: Vector::ZERO,
            relativistic: mps_cosmos::world::RelativisticCorrection::None,
            has_irregular_sources: false,
            nb_parallel: false,
            ff_simd: ff,
            frame_origin: Offset::ZERO,
            frame_angular_velocity: Vector::ZERO,
            celestial_positions: None,
            frame_positions: None,
            space_weather: None,
            atmosphere_model: None,
        };
        let ctx_simd = mk(true);
        let ctx_serial = mk(false);
        let probe = Vector::new(7.0e6, 0.0, 0.0);
        let iters = 3000;
        let t_simd = {
            let t0 = Instant::now();
            for _ in 0..iters {
                black_box(total_acceleration(
                    Position::from_vector(probe),
                    Vector::ZERO,
                    5.972e24,
                    sat_hdl,
                    &ctx_simd,
                    None,
                ));
            }
            t0.elapsed()
        };
        let t_serial = {
            let t0 = Instant::now();
            for _ in 0..iters {
                black_box(total_acceleration(
                    Position::from_vector(probe),
                    Vector::ZERO,
                    5.972e24,
                    sat_hdl,
                    &ctx_serial,
                    None,
                ));
            }
            t0.elapsed()
        };
        let ns_s = t_simd.as_nanos() as f64 / iters as f64;
        let ns_c = t_serial.as_nanos() as f64 / iters as f64;
        println!(
            "FARFIELD m={m} SIMD={ns_s:.1}ns/call serial={ns_c:.1}ns/call speedup={:.2}x",
            ns_c / ns_s,
        );
    }
}

/// P2 (2026-09 multithreading adaptation) -- inner-M parallel routing lock-down: the three-segment parallel composition of
/// `accel_routable` (`celestial_segment` -> one `n_body_acceleration_reduce` sum ->
/// `add_perturbation_segment` term by term) must be **bit-identical** to the serial `total_acceleration`
/// -- including the worst case with "celestial gravity + n-body + atmospheric drag perturbation" all enabled (historically the old
/// composition order of accel_routable was only ulp-equivalent when perturbations were present; this test is the correctness gate
/// before the default routing was flipped).
///
/// It compares end to end through the public `verlet_step` (which internally goes through `accel_routable`): two ctxs differing only in
/// `nb_parallel` advance the same initial rigid body one step each, and the final positions/velocities are **bit-identical as f64**.
#[test]
fn nb_parallel_routing_bit_identical() {
    use mps_cosmos::gravity::CelestialSource;
    use mps_cosmos::integrator::verlet_step;
    use mps_cosmos::world::PerturbationConfig;

    let earth = get_celestial_body(CelestialBodyId::Earth);
    // Celestial source: the full spherical-harmonic branch (2-10 R_eq), the most expensive and the best test of the routing.
    let celestials = [CelestialSource::new(earth, 2)];

    // n-body sources: M=16 (>= NB_PARALLEL_MIN_SOURCES=8, triggering the inner parallel reduction).
    const M: usize = 16;
    let probe_hdl = RigidBodyHandle::from_raw_parts(500, 0); // does not coincide with any source
    let mut sources: Vec<NBodySource> = Vec::with_capacity(M);
    let mut positions = vec![Vector::ZERO; 1000 + M];
    let rots = vec![Rotation::IDENTITY; 1000 + M];
    let mut pos_gm: Vec<(Vector, f64)> = Vec::with_capacity(M);
    let mut rng = 0x9e3779b97f4a7c15u64;
    for i in 0..M {
        rng = rng
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        let a = (rng & 0xffff) as f64 * 2.0 * std::f64::consts::PI / 65535.0;
        rng = rng
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        let b = ((rng >> 16) & 0xffff) as f64 * std::f64::consts::PI / 65535.0;
        let rad = 1.2e7 + ((rng >> 32) & 0xffff) as f64 * 1.5e7;
        let p = Vector::new(
            rad * b.sin() * a.cos(),
            rad * b.cos(),
            rad * b.sin() * a.sin(),
        );
        let h = RigidBodyHandle::from_raw_parts(1000 + i as u32, 0);
        let gm = 6.0e20 + (i as f64) * 1.0e19;
        sources.push(NBodySource::monopole(h, gm));
        positions[1000 + i] = p;
        pos_gm.push((p, gm));
    }

    // Perturbation: atmospheric drag (depends on velocity -> goes through the perturbation segment; central_body feeds the atmosphere model).
    let cfg = PerturbationConfig {
        enable_drag: true,
        drag_coefficient: 0.04,
        area: 2.5,
        ..Default::default()
    };

    let make_ctx = |nb_parallel: bool| AccelContext {
        celestials: &celestials,
        n_body_sources: &sources,
        source_positions: &positions,
        source_rotations: &rots,
        source_pos_gm: &pos_gm,
        softening_sq: 0.0,
        central_body: Some(earth),
        sun_position: Vector::ZERO,
        relativistic: mps_cosmos::world::RelativisticCorrection::None,
        has_irregular_sources: false,
        nb_parallel,
        ff_simd: mps_cosmos::integrator::ff_simd_enabled(),
        frame_origin: Offset::ZERO,
        frame_angular_velocity: Vector::ZERO,
        celestial_positions: None,
        frame_positions: None,
        space_weather: None,
        atmosphere_model: None,
    };
    let ctx_serial = make_ctx(false);
    let ctx_parallel = make_ctx(true);

    // Two probe positions: low orbit (< 2 R_eq ellipsoid branch + obvious atmospheric drag) and mid orbit
    // (2-10 R_eq full spherical-harmonic branch, atmosphere near zero but the velocity term is still evaluated).
    let probes = [
        (Vector::new(7.5e6, 0.0, 0.0), Vector::new(0.0, 7.3e3, 1.2e3)),
        (
            Vector::new(2.4e7, 3.0e6, -1.0e6),
            Vector::new(-2.0e3, 3.8e3, 0.0),
        ),
    ];
    let mass = 1000.0;
    let dt = 30.0;
    for (pos0, vel0) in probes {
        let mut body_serial = satellite_builder(mass, pos0, vel0, 1.0).build();
        let mut body_parallel = satellite_builder(mass, pos0, vel0, 1.0).build();
        let a0 = total_acceleration(
            Position::from_vector(pos0),
            vel0,
            mass,
            probe_hdl,
            &ctx_serial,
            Some(&cfg),
        );
        verlet_step(
            &mut body_serial,
            a0,
            &ctx_serial,
            mass,
            probe_hdl,
            Some(cfg),
            dt,
        );
        verlet_step(
            &mut body_parallel,
            a0,
            &ctx_parallel,
            mass,
            probe_hdl,
            Some(cfg),
            dt,
        );
        assert_eq!(
            body_serial.translation(),
            body_parallel.translation(),
            "parallel routing and serial positions are not bit-identical pos0={pos0:?}"
        );
        assert_eq!(
            body_serial.linvel(),
            body_parallel.linvel(),
            "parallel routing and serial velocities are not bit-identical pos0={pos0:?}"
        );
    }
}

/// P2 (2026-09 multithreading adaptation) -- the load-aware default routing heuristic for inner-M parallelism:
/// enabled when M >= 8 and N <= 64 (outer per-body parallelism cannot fill the machine); serial otherwise.
/// It is skipped when `COSMOS_NB_PARALLEL` is set explicitly (forcing on/off) -- the env is process-global.
#[test]
fn nb_parallel_workload_routing_heuristic() {
    if std::env::var("COSMOS_NB_PARALLEL").is_ok() {
        return; // with an explicit override the default routing does not apply, so there is nothing to check
    }
    let f = mps_cosmos::integrator::nb_parallel_for_workload;
    assert!(
        f(10, 16),
        "small N and large M: inner parallelism should be on"
    );
    assert!(f(1, 8), "M=8 threshold boundary: should be on");
    assert!(!f(10, 7), "M below the floor: should be serial");
    assert!(
        !f(65, 16),
        "outer per-body parallelism is saturated: keep the inner one off to avoid oversubscription"
    );
    assert!(!f(1000, 512), "large N: outer parallelism is enough");
}

/// Explicit-integrator perturbation segment: solar-wind dynamic pressure, eclipse attenuation and
/// Chandrasekhar dynamical friction used to be applied only on the `RapierForce` injection path.
/// With one of them enabled and every other perturbation off, `total_acceleration` (no gravity
/// sources) must equal that term's own `force / mass`, and disabling the switch must drop the
/// contribution to zero.
///
/// Hut (1981) tidal torque is not covered: the injection path applies it as a torque impulse, and
/// the spin sample plus the inertia tensor it would need are not on `AccelContext`.
#[test]
fn explicit_path_solar_wind_matches_force_over_mass_and_switch_gates_it() {
    use mps_cosmos::perturbation::solar_wind_pressure_force;
    use mps_cosmos::world::PerturbationConfig;

    let mass = 1000.0;
    let pos = Vector::new(1.5e11, 0.0, 0.0);
    let vel = Vector::new(2.9e4, 1.0e3, 0.0);
    let handle = RigidBodyHandle::from_raw_parts(0, 0);
    let ctx = AccelContext {
        celestials: &[],
        n_body_sources: &[],
        source_positions: &[],
        source_rotations: &[],
        source_pos_gm: &[],
        softening_sq: 0.0,
        central_body: None,
        sun_position: Vector::ZERO,
        relativistic: mps_cosmos::world::RelativisticCorrection::None,
        has_irregular_sources: false,
        nb_parallel: false,
        ff_simd: false,
        frame_origin: Offset::ZERO,
        frame_angular_velocity: Vector::ZERO,
        celestial_positions: None,
        frame_positions: None,
        space_weather: None,
        atmosphere_model: None,
    };

    let enabled = PerturbationConfig {
        enable_solar_wind: true,
        solar_wind_proton_density: 5.0e6,
        solar_wind_speed: 4.0e5,
        solar_wind_area: 10.0,
        ..Default::default()
    };
    let sun_to_body = pos - ctx.sun_position;
    let expected = solar_wind_pressure_force(
        sun_to_body,
        vel,
        enabled.solar_wind_proton_density,
        enabled.solar_wind_speed,
        enabled.solar_wind_area,
    )
    .expect("the chosen solar-wind parameters produce a force")
        / mass;
    assert_ne!(
        expected,
        Vector::ZERO,
        "the term under test must be nonzero"
    );

    let got = total_acceleration(
        Position::from_vector(pos),
        vel,
        mass,
        handle,
        &ctx,
        Some(&enabled),
    );
    assert_eq!(
        got, expected,
        "enabled solar wind must be exactly force/mass and nothing else"
    );

    let disabled = PerturbationConfig {
        enable_solar_wind: false,
        ..enabled
    };
    let off = total_acceleration(
        Position::from_vector(pos),
        vel,
        mass,
        handle,
        &ctx,
        Some(&disabled),
    );
    assert_eq!(
        off,
        Vector::ZERO,
        "disabling the switch must drop the solar-wind contribution to zero"
    );

    // Keep the solar-wind geometry fixed near Earth so an origin fallback would produce drag.
    let earth = get_celestial_body(CelestialBodyId::Earth);
    let mut source = mps_cosmos::gravity::CelestialSource::new(earth, 0);
    source.enabled = false;
    let probe = Vector::new(earth.equatorial_radius + 1.0e3, 0.0, 0.0);
    let unresolved = AccelContext {
        central_body: Some(earth),
        celestials: std::slice::from_ref(&source),
        celestial_positions: Some(&[None]),
        sun_position: probe - sun_to_body,
        ..ctx
    };
    let acceleration = |enable_drag| {
        let config = PerturbationConfig {
            enable_drag,
            area: 2.0,
            drag_coefficient: 2.2,
            ..enabled
        };
        total_acceleration(
            Position::from_vector(probe),
            vel,
            mass,
            handle,
            &unresolved,
            Some(&config),
        )
    };
    let without_drag = acceleration(false);
    assert_eq!(without_drag, expected);
    assert_eq!(
        acceleration(true),
        without_drag,
        "an unresolved central body must skip drag without suppressing solar wind"
    );
}

/// Post-Newtonian corrections must use the probe's displacement from the central body, not the probe's absolute coordinates.
///
/// `celestial_acceleration` already forms that displacement (`Offset::between(probe, source)`, from the centre toward the
/// probe). Feeding `probe.to_vector()` instead is correct only while the central body sits at the origin. With the centre
/// elsewhere, `total_acceleration` must match the Newtonian term plus `post_newtonian_full` of the relative vector, and
/// must differ from the same formula fed the probe's absolute coordinates.
#[test]
fn post_newtonian_uses_offset_from_off_origin_central_body() {
    use mps_cosmos::gravity::CelestialSource;
    use mps_formula::ffi::Vec3;
    use mps_formula::integrators::post_newtonian_full;

    let earth = get_celestial_body(CelestialBodyId::Earth);
    let mut source = CelestialSource::new(earth, 0);
    let center = Vector::new(4.0e7, -1.5e7, 2.0e6);
    source.position = center;

    let probe = Vector::new(4.0e7 + 7.0e6, -1.5e7, 2.0e6);
    let velocity = Vector::new(0.0, 7.5e3, 0.0);
    let relative = probe - center;
    let handle = RigidBodyHandle::from_raw_parts(0, 0);
    let make_ctx = |mode| AccelContext {
        celestials: std::slice::from_ref(&source),
        n_body_sources: &[],
        source_positions: &[],
        source_rotations: &[],
        source_pos_gm: &[],
        softening_sq: 0.0,
        central_body: Some(earth),
        sun_position: Vector::ZERO,
        relativistic: mode,
        has_irregular_sources: false,
        nb_parallel: false,
        ff_simd: false,
        frame_origin: Offset::ZERO,
        frame_angular_velocity: Vector::ZERO,
        celestial_positions: None,
        frame_positions: None,
        space_weather: None,
        atmosphere_model: None,
    };

    let to_vec3 = |v: Vector| Vec3 {
        x: v.x,
        y: v.y,
        z: v.z,
    };
    let from_vec3 = |v: Vec3| Vector::new(v.x, v.y, v.z);
    let vel = to_vec3(velocity);
    let pn_relative = from_vec3(post_newtonian_full(to_vec3(relative), vel, earth.gm));
    let pn_absolute = from_vec3(post_newtonian_full(to_vec3(probe), vel, earth.gm));
    assert_ne!(
        pn_relative, pn_absolute,
        "the fixture must separate the relative vector from the absolute probe coordinates"
    );

    let newtonian_ctx = make_ctx(mps_cosmos::world::RelativisticCorrection::None);
    let full_ctx = make_ctx(mps_cosmos::world::RelativisticCorrection::Full);
    let newtonian = total_acceleration(
        Position::from_vector(probe),
        velocity,
        1000.0,
        handle,
        &newtonian_ctx,
        None,
    );
    let got = total_acceleration(
        Position::from_vector(probe),
        velocity,
        1000.0,
        handle,
        &full_ctx,
        None,
    );
    assert_eq!(
        got,
        newtonian + pn_relative,
        "Full post-Newtonian acceleration must be the Newtonian term plus the formula of the relative vector"
    );
    assert_ne!(
        got,
        newtonian + pn_absolute,
        "the probe's absolute coordinates are not the position relative to an off-origin central body"
    );
}

#[test]
fn frame_aware_force_offsets_preserve_sector_residuals_and_probe_basis() {
    use mps_cosmos::frames::{FrameGraph, FrameLevel};
    use mps_cosmos::gravity::{CelestialSource, NBodySource, point_mass_acceleration};
    use mps_cosmos::integrator::{FramePosition, FramePositionContext};
    use mps_cosmos::sector::{SectorIndex, SectorLattice};
    use mps_formula::celestial_data::CelestialBody;

    let body = Box::leak(Box::new(CelestialBody {
        name: "point-mass-test",
        gm: 1.0,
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
    }));
    let mut celestial = CelestialSource::new(body, 0);
    let mut graph = FrameGraph::new();
    let galaxy = graph.add_root_leveled(FrameLevel::Galaxy);
    let lattice = SectorLattice::new(53).unwrap();
    let left = graph
        .add_sector(galaxy, lattice, SectorIndex::new(2, 0, 0))
        .unwrap();
    let right = graph
        .add_sector(galaxy, lattice, SectorIndex::new(3, 0, 0))
        .unwrap();
    let edge = lattice.edge();
    let probe_right = Position::new(0.25, 0.0, 0.0);
    let source_left = Position::new(edge - 1.0, 0.0, 0.0);
    let handle_probe = RigidBodyHandle::from_raw_parts(0, 0);
    let handle_source = RigidBodyHandle::from_raw_parts(1, 0);
    let n_body = [NBodySource::monopole(handle_source, 1.0)];
    let source_positions = [Vector::ZERO; 2];
    let source_rotations = [Rotation::IDENTITY; 2];
    let source_pos_gm = [(Vector::ZERO, 1.0)];
    let empty_celestial_frames: [Option<FramePosition>; 0] = [];
    let empty_n_body_frames: [Option<FramePosition>; 0] = [];
    let make_context = |frame_positions| AccelContext {
        celestials: &[],
        n_body_sources: &n_body,
        source_positions: &source_positions,
        source_rotations: &source_rotations,
        source_pos_gm: &source_pos_gm,
        softening_sq: 0.0,
        central_body: None,
        sun_position: Vector::ZERO,
        relativistic: mps_cosmos::world::RelativisticCorrection::None,
        has_irregular_sources: false,
        nb_parallel: false,
        ff_simd: false,
        frame_origin: Offset::ZERO,
        frame_angular_velocity: Vector::ZERO,
        celestial_positions: None,
        frame_positions,
        space_weather: None,
        atmosphere_model: None,
    };

    // Cross-sector source/probe endpoints retain their lattice delta until the
    // final subtraction. Both integration-force entry points must agree with
    // the exact FrameGraph separation in either direction.
    let source_left_endpoint = [Some(FramePosition {
        frame: Some(left),
        position: source_left,
    })];
    let right_context = make_context(Some(FramePositionContext {
        graph: &graph,
        probe_frame: Some(right),
        celestial: &empty_celestial_frames,
        n_body: &source_left_endpoint,
    }));
    let expected_toward_left = point_mass_acceleration(Offset::new(1.25, 0.0, 0.0), 1.0);
    assert_eq!(
        total_acceleration(
            probe_right,
            Vector::ZERO,
            1.0,
            handle_probe,
            &right_context,
            None,
        ),
        expected_toward_left
    );

    let source_right_endpoint = [Some(FramePosition {
        frame: Some(right),
        position: probe_right,
    })];
    let left_context = make_context(Some(FramePositionContext {
        graph: &graph,
        probe_frame: Some(left),
        celestial: &empty_celestial_frames,
        n_body: &source_right_endpoint,
    }));
    let probe_left = Position::new(edge - 1.0, 0.0, 0.0);
    let expected_toward_right = point_mass_acceleration(Offset::new(-1.25, 0.0, 0.0), 1.0);
    assert_eq!(
        total_acceleration(
            probe_left,
            Vector::ZERO,
            1.0,
            handle_probe,
            &left_context,
            None,
        ),
        expected_toward_right,
        "reversing source and probe must preserve the 1.25 m separation magnitude"
    );

    // Same-frame separations keep their direct local subtraction semantics.
    let same_frame_source = [Some(FramePosition {
        frame: Some(right),
        position: Position::new(-1.0, 0.0, 0.0),
    })];
    let same_context = make_context(Some(FramePositionContext {
        graph: &graph,
        probe_frame: Some(right),
        celestial: &empty_celestial_frames,
        n_body: &same_frame_source,
    }));
    assert_eq!(
        total_acceleration(
            probe_right,
            Vector::ZERO,
            1.0,
            handle_probe,
            &same_context,
            None,
        ),
        expected_toward_left
    );

    // Celestial gravity uses the same frame-aware endpoint path.
    celestial.position = source_left.to_vector();
    celestial.frame = Some(left);
    let celestials = [celestial];
    let celestial_endpoint = [Some(FramePosition {
        frame: Some(left),
        position: source_left,
    })];
    let celestial_context = AccelContext {
        celestials: &celestials,
        n_body_sources: &[],
        source_positions: &[],
        source_rotations: &[],
        source_pos_gm: &[],
        softening_sq: 0.0,
        central_body: None,
        sun_position: Vector::ZERO,
        relativistic: mps_cosmos::world::RelativisticCorrection::None,
        has_irregular_sources: false,
        nb_parallel: false,
        ff_simd: false,
        frame_origin: Offset::ZERO,
        frame_angular_velocity: Vector::ZERO,
        celestial_positions: None,
        frame_positions: Some(FramePositionContext {
            graph: &graph,
            probe_frame: Some(right),
            celestial: &celestial_endpoint,
            n_body: &empty_n_body_frames,
        }),
        space_weather: None,
        atmosphere_model: None,
    };
    assert_eq!(
        total_acceleration(
            probe_right,
            Vector::ZERO,
            1.0,
            handle_probe,
            &celestial_context,
            None,
        ),
        expected_toward_left
    );

    // A rotated probe frame receives the acceleration in its own basis: the
    // world +x attraction becomes local -y after a +90 degree frame rotation.
    let rotated = graph
        .add_child(
            galaxy,
            Offset::ZERO,
            Some(Rotation::from_rotation_z(std::f64::consts::FRAC_PI_2)),
        )
        .unwrap();
    let rotated_source = [Some(FramePosition {
        frame: Some(galaxy),
        position: Position::new(1.0, 0.0, 0.0),
    })];
    let rotated_celestial = [celestials[0]];
    let rotated_context = AccelContext {
        celestials: &rotated_celestial,
        n_body_sources: &[],
        source_positions: &[],
        source_rotations: &[],
        source_pos_gm: &[],
        softening_sq: 0.0,
        central_body: None,
        sun_position: Vector::ZERO,
        relativistic: mps_cosmos::world::RelativisticCorrection::None,
        has_irregular_sources: false,
        nb_parallel: false,
        ff_simd: false,
        frame_origin: Offset::ZERO,
        frame_angular_velocity: Vector::ZERO,
        celestial_positions: None,
        frame_positions: Some(FramePositionContext {
            graph: &graph,
            probe_frame: Some(rotated),
            celestial: &rotated_source,
            n_body: &empty_n_body_frames,
        }),
        space_weather: None,
        atmosphere_model: None,
    };
    let rotated_acc = total_acceleration(
        Position::ORIGIN,
        Vector::ZERO,
        1.0,
        handle_probe,
        &rotated_context,
        None,
    );
    assert!(rotated_acc.x.abs() < 1.0e-14 && (rotated_acc.y + 1.0).abs() < 1.0e-14);
}

#[test]
fn frame_aware_forces_preserve_domain_boundary_separation() {
    use mps_cosmos::domain::{DomainIndex, DomainLattice};
    use mps_cosmos::frames::{FrameGraph, FrameLevel};
    use mps_cosmos::gravity::{CelestialSource, point_mass_acceleration};
    use mps_cosmos::integrator::{FramePosition, FramePositionContext};
    use mps_formula::celestial_data::CelestialBody;

    let body = Box::leak(Box::new(CelestialBody {
        name: "domain-boundary-point-mass",
        gm: 1.0,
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
    }));
    let lattice = DomainLattice::default_domain();
    let gap = 2.0f64.powi(28);
    let source_left = Position::new(lattice.edge() - gap, 0.0, 0.0);
    let mut graph = FrameGraph::new();
    let universe = graph.add_root_leveled(FrameLevel::Universe);
    let left = graph
        .add_domain(universe, lattice, DomainIndex::origin())
        .unwrap();
    let right = graph
        .add_domain(universe, lattice, DomainIndex::new(1, 0, 0))
        .unwrap();

    let handle_probe = RigidBodyHandle::from_raw_parts(0, 0);
    let handle_source = RigidBodyHandle::from_raw_parts(1, 0);
    let n_body = [NBodySource::monopole(handle_source, 1.0)];
    let source_positions = [Vector::ZERO; 2];
    let source_rotations = [Rotation::IDENTITY; 2];
    let source_pos_gm = [(Vector::ZERO, 1.0)];
    let empty_celestial_frames: [Option<FramePosition>; 0] = [];
    let empty_n_body_frames: [Option<FramePosition>; 0] = [];
    let make_n_body_context = |probe_frame, endpoint| AccelContext {
        celestials: &[],
        n_body_sources: &n_body,
        source_positions: &source_positions,
        source_rotations: &source_rotations,
        source_pos_gm: &source_pos_gm,
        softening_sq: 0.0,
        central_body: None,
        sun_position: Vector::ZERO,
        relativistic: mps_cosmos::world::RelativisticCorrection::None,
        has_irregular_sources: false,
        nb_parallel: false,
        ff_simd: false,
        frame_origin: Offset::ZERO,
        frame_angular_velocity: Vector::ZERO,
        celestial_positions: None,
        frame_positions: Some(FramePositionContext {
            graph: &graph,
            probe_frame: Some(probe_frame),
            celestial: &empty_celestial_frames,
            n_body: endpoint,
        }),
        space_weather: None,
        atmosphere_model: None,
    };

    let left_endpoint = [Some(FramePosition {
        frame: Some(left),
        position: source_left,
    })];
    let expected_toward_left = point_mass_acceleration(Offset::new(gap, 0.0, 0.0), 1.0);
    assert!(expected_toward_left.x < 0.0);
    let right_context = make_n_body_context(right, &left_endpoint);
    assert_eq!(
        total_acceleration(
            Position::ORIGIN,
            Vector::ZERO,
            1.0,
            handle_probe,
            &right_context,
            None,
        ),
        expected_toward_left
    );

    let right_endpoint = [Some(FramePosition {
        frame: Some(right),
        position: Position::ORIGIN,
    })];
    let left_context = make_n_body_context(left, &right_endpoint);
    let expected_toward_right = point_mass_acceleration(Offset::new(-gap, 0.0, 0.0), 1.0);
    assert_eq!(
        total_acceleration(
            source_left,
            Vector::ZERO,
            1.0,
            handle_probe,
            &left_context,
            None,
        ),
        expected_toward_right,
        "reversing source and probe must preserve the same boundary gap"
    );

    // Both endpoints are away from their domain origins. Localizing the
    // source first rounds E + 1 to E and would erase the one-metre offset;
    // the force must consume the exact lattice separation directly.
    let boundary_probe = Position::new(lattice.edge(), 0.0, 0.0);
    let boundary_source = Position::new(1.0, 0.0, 0.0);
    let boundary_endpoint = [Some(FramePosition {
        frame: Some(right),
        position: boundary_source,
    })];
    let exact = graph
        .separation(left, boundary_probe, right, boundary_source)
        .unwrap();
    assert_eq!(exact, Offset::new(-1.0, 0.0, 0.0));
    assert_eq!(
        graph
            .position_in(left, boundary_source, right)
            .unwrap()
            .xyz()
            .0
            .to_bits(),
        lattice.edge().to_bits(),
        "the fixture must exercise the lossy source-localization path"
    );
    let boundary_context = make_n_body_context(left, &boundary_endpoint);
    let expected_boundary = point_mass_acceleration(exact, 1.0);
    assert!(expected_boundary.x > 0.0);
    assert_eq!(
        total_acceleration(
            boundary_probe,
            Vector::ZERO,
            1.0,
            handle_probe,
            &boundary_context,
            None,
        ),
        expected_boundary
    );

    // Celestial gravity consumes the same exact endpoint conversion rather
    // than silently skipping the source after a PrecisionExhausted error.
    let mut celestial = CelestialSource::new(body, 0);
    celestial.frame = Some(left);
    celestial.position = source_left.to_vector();
    let celestials = [celestial];
    let celestial_context = AccelContext {
        celestials: &celestials,
        n_body_sources: &[],
        source_positions: &[],
        source_rotations: &[],
        source_pos_gm: &[],
        softening_sq: 0.0,
        central_body: None,
        sun_position: Vector::ZERO,
        relativistic: mps_cosmos::world::RelativisticCorrection::None,
        has_irregular_sources: false,
        nb_parallel: false,
        ff_simd: false,
        frame_origin: Offset::ZERO,
        frame_angular_velocity: Vector::ZERO,
        celestial_positions: None,
        frame_positions: Some(FramePositionContext {
            graph: &graph,
            probe_frame: Some(right),
            celestial: &left_endpoint,
            n_body: &empty_n_body_frames,
        }),
        space_weather: None,
        atmosphere_model: None,
    };
    assert_eq!(
        total_acceleration(
            Position::ORIGIN,
            Vector::ZERO,
            1.0,
            handle_probe,
            &celestial_context,
            None,
        ),
        expected_toward_left
    );
}

#[test]
fn explicit_eclipse_uses_center_relative_geometry_and_is_translation_invariant() {
    use mps_cosmos::frames::{FrameGraph, FrameLevel};
    use mps_cosmos::gravity::CelestialSource;
    use mps_cosmos::integrator::{FramePosition, FramePositionContext};
    use mps_cosmos::world::PerturbationConfig;
    use mps_formula::celestial_data::{AU, CelestialBody, SUN_EQ_RADIUS};

    let central = Box::leak(Box::new(CelestialBody {
        name: "eclipse-center-test",
        gm: 0.0,
        equatorial_radius: 6.371e6,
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
    }));
    let mass = 1000.0;
    let probe = Position::new(
        central.equatorial_radius + 1.0e6,
        central.equatorial_radius + 5.0e3,
        0.0,
    );
    let sun = Vector::new(-AU, 0.0, 0.0);
    let velocity = Vector::new(0.0, 7.5e3, 0.0);
    let handle = RigidBodyHandle::from_raw_parts(0, 0);
    let config = PerturbationConfig {
        enable_solar: true,
        optical_area: 12.0,
        reflectivity: 1.3,
        enable_solar_wind: true,
        solar_wind_proton_density: 5.0e6,
        solar_wind_speed: 4.0e5,
        solar_wind_area: 8.0,
        enable_eclipse: true,
        ..Default::default()
    };

    let run = |frame_shift: f64, include_center: bool, resolve_center: bool, eclipse: bool| {
        let mut graph = FrameGraph::new();
        let root = graph.add_root_leveled(FrameLevel::Galaxy);
        let frame = graph
            .add_child_leveled(
                root,
                Offset::new(frame_shift, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Planet,
            )
            .unwrap();
        let root_sun = sun + Vector::new(frame_shift, 0.0, 0.0);
        let sun_local = graph
            .position_in(frame, Position::from_vector(root_sun), root)
            .unwrap()
            .to_vector();
        let sources = if include_center {
            vec![CelestialSource::new(central, 0)]
        } else {
            Vec::new()
        };
        let celestial_frames = [resolve_center.then_some(FramePosition {
            frame: Some(frame),
            position: Position::ORIGIN,
        })];
        let n_body_frames: [Option<FramePosition>; 0] = [];
        let frame_positions = FramePositionContext {
            graph: &graph,
            probe_frame: Some(frame),
            celestial: &celestial_frames,
            n_body: &n_body_frames,
        };
        let ctx = AccelContext {
            celestials: &sources,
            n_body_sources: &[],
            source_positions: &[],
            source_rotations: &[],
            source_pos_gm: &[],
            softening_sq: 0.0,
            central_body: include_center.then_some(central),
            sun_position: sun_local,
            relativistic: mps_cosmos::world::RelativisticCorrection::None,
            has_irregular_sources: false,
            nb_parallel: false,
            ff_simd: false,
            frame_origin: Offset::ZERO,
            frame_angular_velocity: Vector::ZERO,
            celestial_positions: None,
            frame_positions: Some(frame_positions),
            space_weather: None,
            atmosphere_model: None,
        };
        let config = PerturbationConfig {
            enable_eclipse: eclipse,
            ..config
        };
        total_acceleration(probe, velocity, mass, handle, &ctx, Some(&config))
    };

    let sun_to_probe = Offset::between(probe, Position::from_vector(sun));
    let solar = mps_cosmos::perturbation::solar_pressure_force(
        sun_to_probe.to_vector(),
        -sun_to_probe.to_vector() / sun_to_probe.length(),
        config.optical_area,
        config.reflectivity,
        AU,
    );
    let solar_wind = mps_cosmos::perturbation::solar_wind_pressure_force(
        sun_to_probe.to_vector(),
        velocity,
        config.solar_wind_proton_density,
        config.solar_wind_speed,
        config.solar_wind_area,
    )
    .expect("valid solar-wind parameters");
    let raw_acceleration = solar / mass + solar_wind / mass;
    let expected_attenuation = mps_cosmos::perturbation::eclipse_attenuation(
        probe.to_vector(),
        sun,
        central.equatorial_radius,
        SUN_EQ_RADIUS,
    );
    assert!(
        expected_attenuation > 0.0 && expected_attenuation < 1.0,
        "fixture must exercise partial eclipse, got {expected_attenuation}"
    );

    let unshifted = run(0.0, true, true, true);
    let translated = run(2.0_f64.powi(53), true, true, true);
    assert_eq!(
        translated, unshifted,
        "translating the probe, Sun and central frame together must preserve eclipse attenuation"
    );
    let expected = raw_acceleration * expected_attenuation;
    assert!(
        (unshifted - expected).length() <= expected.length() * 1.0e-14,
        "solar radiation and solar wind must share the center-relative eclipse factor: {unshifted:?} vs {expected:?}"
    );
    assert_eq!(
        run(0.0, true, true, false),
        raw_acceleration,
        "eclipse=false must retain the unattenuated default force bit-for-bit"
    );
    assert_eq!(
        run(0.0, true, false, true),
        raw_acceleration,
        "an unresolved central frame must leave both solar terms unattenuated"
    );
    assert_eq!(
        run(0.0, false, false, true),
        raw_acceleration,
        "without a registered central body both solar terms must remain unattenuated"
    );
}
