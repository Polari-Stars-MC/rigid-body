//! `mps_cosmos::frame_replay` tests -- guarding the **replayer** of the v3 recording.
//!
//! Recording only **writes** frame state; writing it in does not mean it can be read back and keep running. This group pins
//! "read it back and keep running" -- and **bit for bit**:
//!
//! 1. **Encode -> decode round trip is lossless**: every byte of the frame table and the framed-body table matches (including the
//!    `+1` encoding, the `f64::from_bits` packed handles, and the conversion between root-relative and parent-relative quantities).
//! 2. **checkpoint/resume is bit-identical**: run 600 steps, take a recording at step 300, restore it into a new world and run 300 more
//!    steps; the final state is **bit-identical** to "run all 600 steps at once".
//!    That is the real meaning of "replay a recording", and the executable evidence for "only by recording the authoritative state
//!    can you start from the same initial state".
//! 3. **A rotating frame must be bit-identical too**: frame poses advance inside `step`, so a restore that omits the current
//!    `angular_velocity` and `rotation` makes the continuation drift -- this group pins exactly that.
//! 4. **Reject illegal input**: v1/v2 frames carry no frame segment (nothing to restore from), truncated blobs,
//!    non-integer counts, forged parents.
//!

#[cfg(test)]
mod tests {
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::frame_replay::{
        LANES_PER_BODY, RECORDING_MAGIC_V1, RECORDING_MAGIC_V2, RECORDING_MAGIC_V3, ReplayError,
        SCOPE_SLOTS, decode_recording, restore_frame,
    };
    use mps_cosmos::frames::FrameError;
    use mps_cosmos::gravity::CelestialSource;
    use mps_cosmos::offset::{Offset, Position};
    use mps_cosmos::sector::SectorIndex;
    use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration, StepResult};
    use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};
    use rapier3d::prelude::{RigidBodyHandle, Vector};

    fn frame_world(orbit: OrbitIntegration) -> CosmosWorld {
        CosmosWorld::new(CosmosWorldConfig {
            gravity: Vector::ZERO,
            dt: 1.0,
            solver_iterations: 4,
            ccd_substeps: 0,
            n_body_softening_sq: 0.0,
            orbit_integration: orbit,
            verlet_substeps: 1,
            ..CosmosWorldConfig::default()
        })
    }

    fn circular_velocity(gm: f64, r: f64) -> f64 {
        (gm / r).sqrt()
    }

    /// A multi-scale scenario: root frame -> galaxy frame (`1e26 m`) -> planet frame (`1.5e11 m`),
    /// with two framed bodies (one orbiting in the planet frame, one drifting slowly in the galaxy frame).
    ///
    /// Returns `(world, handle table)`.
    fn build_scene() -> (CosmosWorld, Vec<RigidBodyHandle>) {
        let gm = get_celestial_body(CelestialBodyId::Earth).gm;
        let mut w = frame_world(OrbitIntegration::Verlet);
        let root = w.frames_mut().graph_mut().add_root();
        let galaxy = w
            .frames_mut()
            .graph_mut()
            .add_child(root, Offset::new(1e26, 0.0, 0.0), None)
            .unwrap();
        let planet = w
            .frames_mut()
            .graph_mut()
            .add_child(galaxy, Offset::new(1.5e11, 0.0, 0.0), None)
            .unwrap();

        // Body 0: a 7000 km circular orbit in the planet frame.
        let mut b0 = satellite_builder(
            1000.0,
            Vector::ZERO,
            Vector::new(0.0, circular_velocity(gm, 7.0e6), 0.0),
            0.1,
        );
        b0 = b0.gravity_scale(0.0);
        let h0 = w.insert_body(b0);
        // Body 1: drifting slowly in the galaxy frame (no forces, pure inertia).
        let mut b1 = satellite_builder(500.0, Vector::ZERO, Vector::new(3.0, 0.0, 0.0), 0.2);
        b1 = b1.gravity_scale(0.0);
        let h1 = w.insert_body(b1);

        // The celestial source sits at the planet-frame origin (`1e26 + 1.5e11` in the root frame).
        let mut src = CelestialSource::new(
            get_celestial_body(CelestialBodyId::Earth),
            get_celestial_body(CelestialBodyId::Earth).max_degree,
        );
        src.position = Vector::new(1e26 + 1.5e11, 0.0, 0.0);
        w.add_celestial(src);

        w.assign_frame_local(h0, planet, Position::new(7.0e6, 0.0, 0.0))
            .expect("body 0 into planet frame");
        w.assign_frame_local(h1, galaxy, Position::new(1.0e5, 0.0, 0.0))
            .expect("body 1 into galaxy frame");

        (w, vec![h0, h1])
    }

    /// Concatenate the two Vecs of `encode_frame_recording` into one **complete v3 blob**
    /// （`[frame_count=1, dropped=0, magic, body_count, dt, bodies, event_count=0,
    ///    scopes.., attaches..]`), i.e. the single-frame form of `debug_recording_export`.
    ///
    /// Hand-built rather than calling `mps-core`: `mps-cosmos` must not depend on it (the
    /// one-way dependency rule), and the replayer must be able to consume **any** blob
    /// matching the v3 layout. This also proves the two layouts really agree.
    ///
    /// **Note: hand-writing `RECORDING_MAGIC_V3` here hides a class of real defect.** `mps-core`'s
    /// `RecordedFrame::magic()` picks the version by **content**: as soon as one scope carries sector
    /// metadata (slot 12 non-zero) it writes `MPSDR04`. So a real recording with block frames is v4, and hard-coding
    /// v3 here would leave the "v4 decode path" entirely untested. `real_magic_for` computes the magic that
    /// should be written by the same rule, so only the tests that use it really cover the recording side.
    fn real_magic_for(scopes: &[[f64; mps_cosmos::frame_replay::SCOPE_SLOTS]]) -> u64 {
        // Same rule as `mps-core::rapier::debug_recording::RecordedFrame::magic()`:
        // any scope with a non-zero slot 12 (`edge_exp + 1`) -> v4.
        if scopes.iter().any(|s| s[12] != 0.0) {
            mps_cosmos::frame_replay::RECORDING_MAGIC_V4
        } else {
            RECORDING_MAGIC_V3
        }
    }

    fn encode_as_blob(w: &CosmosWorld, dt: f64, bodies: usize) -> Vec<f64> {
        let (scopes, attaches, _domains) = w.encode_frame_recording();
        encode_slots_as_blob(&scopes, &attaches, dt, bodies, RECORDING_MAGIC_V3)
    }

    /// Pick the magic by **content** and assemble the blob (what the real recording side does).
    fn encode_as_real_blob(w: &CosmosWorld, dt: f64, bodies: usize) -> Vec<f64> {
        let (scopes, attaches, _domains) = w.encode_frame_recording();
        let magic = real_magic_for(&scopes);
        encode_slots_as_blob(&scopes, &attaches, dt, bodies, magic)
    }

    fn encode_slots_as_blob(
        scopes: &[[f64; mps_cosmos::frame_replay::SCOPE_SLOTS]],
        attaches: &[[f64; mps_cosmos::frame_replay::ATTACH_SLOTS]],
        dt: f64,
        bodies: usize,
        magic: u64,
    ) -> Vec<f64> {
        let mut blob = vec![
            1.0, // frame_count
            0.0, // dropped
            f64::from_bits(magic),
            bodies as f64,
            dt,
        ];
        // The 13-lane body table: the replayer does not decode it (the authoritative state is in the attach segment), but the length
        // must be right, otherwise the cursor misaligns. Filling zeros is enough.
        blob.extend(std::iter::repeat_n(0.0, bodies * (1 + LANES_PER_BODY)));
        blob.push(0.0); // event_count = 0
        blob.push(scopes.len() as f64);
        for s in scopes {
            blob.extend_from_slice(s);
        }
        blob.push(attaches.len() as f64);
        for a in attaches {
            blob.extend_from_slice(a);
        }
        blob
    }

    /// A bit-level snapshot: the raw bits of the frame table (origin/pose/angular velocity) + framed bodies (in-frame coordinates/velocity).
    fn bit_snapshot(w: &CosmosWorld) -> Vec<u64> {
        let mut bits = Vec::new();
        let graph = w.frames().graph();
        for i in 0..graph.len() as u32 {
            let id = mps_cosmos::frames::FrameId::from_index(i);
            let Some(_f) = graph.frame(id) else { continue };
            bits.push(id.index() as u64);
            let origin = graph.origin_in_root(id).unwrap();
            for v in [origin.xyz().0, origin.xyz().1, origin.xyz().2] {
                bits.push(v.to_bits());
            }
            let rot = graph.rotation_in_root(id).unwrap();
            for v in [rot.x, rot.y, rot.z, rot.w] {
                bits.push(v.to_bits());
            }
            let omega = graph.frame(id).unwrap().angular_velocity();
            for v in [omega.x, omega.y, omega.z] {
                bits.push(v.to_bits());
            }
        }
        for h in w.frames().framed_handles() {
            let state = w.frames().state(*h).unwrap();
            let (idx, generation) = h.into_raw_parts();
            bits.push(((idx as u64) << 32) | generation as u64);
            bits.push(state.frame().index() as u64);
            for v in [
                state.position().xyz().0,
                state.position().xyz().1,
                state.position().xyz().2,
            ] {
                bits.push(v.to_bits());
            }
            for v in [state.velocity.x, state.velocity.y, state.velocity.z] {
                bits.push(v.to_bits());
            }
        }
        bits
    }

    // ------------------------------------------------------ 1. Encode/decode round trip

    #[test]
    fn encode_decode_roundtrip_is_lossless() {
        let (w, handles) = build_scene();
        let recording = decode_recording(&encode_as_blob(&w, 1.0, 2)).expect("decode");

        assert_eq!(recording.len(), 1, "one frame in the blob");
        let frame = &recording[0];
        assert_eq!(frame.dt, 1.0);
        assert_eq!(frame.frames.len(), 3, "root + galaxy + planet");
        assert_eq!(frame.attaches.len(), 2, "two framed bodies");

        // The frame ids must match bit for bit (the `+1` encoding: id 0 -> slot value 1).
        assert_eq!(frame.frames[0].frame.index(), 0, "root frame id");
        assert_eq!(frame.frames[1].frame.index(), 1, "galaxy frame id");
        assert_eq!(frame.frames[2].frame.index(), 2, "planet frame id");
        // Topology: the root has no parent and the rest hang level by level.
        assert!(frame.frames[0].parent.is_none(), "root has no parent");
        assert_eq!(frame.frames[1].parent.unwrap().index(), 0);
        assert_eq!(frame.frames[2].parent.unwrap().index(), 1);

        // Origins are **parent-relative** (only a direct copy is bit-reversible): galaxy is 1e26 relative to the root and
        // planet is 1.5e11 relative to galaxy. Storing root-relative quantities would add one irreversible recomputation on restore.
        assert_eq!(
            frame.frames[1].origin.xyz().0,
            1e26,
            "galaxy origin is parent-relative to root"
        );
        let planet_origin = frame.frames[2].origin.xyz().0;
        assert_eq!(
            planet_origin, 1.5e11,
            "planet origin must be parent-relative, got {planet_origin}"
        );

        // The in-frame authoritative coordinates of a framed body must be lossless (exactly what the 13 lanes cannot do).
        let a0 = frame
            .attaches
            .iter()
            .find(|a| a.frame.index() == 2)
            .expect("planet-frame body");
        assert_eq!(a0.position.xyz().0, 7.0e6, "frame-local x survives exactly");

        // Handles: unpacking the packed value (including the +1) must give back the original handle.
        let expected: Vec<u64> = handles
            .iter()
            .map(|h| {
                let (i, g) = h.into_raw_parts();
                (((i as u64) << 32) | g as u64).wrapping_add(1)
            })
            .collect();
        let got: Vec<u64> = frame.attaches.iter().map(|a| a.packed_handle).collect();
        for e in &expected {
            assert!(got.contains(e), "packed handle {e} must round-trip");
        }
    }

    // -------------------------------------------------- 2. checkpoint/resume

    /// **The core guard**: 600-step check/resume is bit-identical.
    ///
    /// The method is not "run the same script twice" (that only proves determinism), it is:
    /// run 600 steps -> take a recording at step 300 -> restore from it into a new world -> run 300 more steps ->
    /// compare bit for bit with the "ran all the way" final state. Any inexact restore diverges.
    #[test]
    fn checkpoint_resume_600_steps_is_bit_identical() {
        const SPLIT: usize = 300;
        const TOTAL: usize = 600;

        // (a) Baseline: run all the way.
        let (mut a, _) = build_scene();
        for _ in 0..TOTAL {
            assert!(matches!(a.step(1.0), StepResult::Stepped(_)));
        }
        let baseline = bit_snapshot(&a);

        // (b) Run to SPLIT and take a recording.
        let (mut b, _) = build_scene();
        for _ in 0..SPLIT {
            assert!(matches!(b.step(1.0), StepResult::Stepped(_)));
        }
        let blob = encode_as_blob(&b, 1.0, 2);
        let recorded = decode_recording(&blob).expect("decode mid-run");

        // (c) New world: the same scenario (same handles), then overwrite the state with the recording.
        //
        // Note the order: build the scenario first (to get the same arena slots/handles), then `restore_frame`.
        // The replayer **changes state** rather than **swapping worlds** -- the same semantics as the existing record_replay approach.
        let (mut c, _) = build_scene();
        restore_frame(&mut c, &recorded[0]).expect("restore");

        // Immediately after the restore it should be bit-identical (assert this separately first, otherwise a mismatch in the later 300 steps cannot be localised).
        assert_eq!(
            bit_snapshot(&c),
            bit_snapshot(&b),
            "restore must reproduce the recorded state bit-for-bit"
        );

        for _ in 0..(TOTAL - SPLIT) {
            assert!(matches!(c.step(1.0), StepResult::Stepped(_)));
        }
        let resumed = bit_snapshot(&c);

        assert_eq!(
            resumed.len(),
            baseline.len(),
            "frame/body tables must have the same shape"
        );
        for (i, (x, y)) in resumed.iter().zip(baseline.iter()).enumerate() {
            assert_eq!(
                x, y,
                "bit divergence at snapshot lane {i} after checkpoint/resume \
                 (x = {:#018x}, y = {:#018x})",
                x, y
            );
        }
    }

    // ------------------------------------------------ 3. A rotating frame must be bit-identical too

    /// A rotating frame's pose advances inside `step`; a restore that omits the current `rotation` and
    /// `angular_velocity` restarts from the wrong angle and gets Coriolis/centrifugal completely wrong.
    #[test]
    fn rotating_frame_checkpoint_resume_is_bit_identical() {
        let gm = get_celestial_body(CelestialBodyId::Earth).gm;
        let build = || {
            let mut w = frame_world(OrbitIntegration::Verlet);
            let root = w.frames_mut().graph_mut().add_root();
            // Planet-fixed frame: rotating about +z at 7.3e-5 rad/s (the Earth's spin rate).
            let spin = w
                .frames_mut()
                .graph_mut()
                .add_child_spinning(root, Offset::ZERO, None, Vector::new(0.0, 0.0, 7.292e-5))
                .unwrap();
            let mut b = satellite_builder(
                1000.0,
                Vector::ZERO,
                Vector::new(0.0, circular_velocity(gm, 7.0e6), 0.0),
                0.1,
            );
            b = b.gravity_scale(0.0);
            let h = w.insert_body(b);
            let mut src = CelestialSource::new(
                get_celestial_body(CelestialBodyId::Earth),
                get_celestial_body(CelestialBodyId::Earth).max_degree,
            );
            src.position = Vector::ZERO;
            w.add_celestial(src);
            w.assign_frame_local(h, spin, Position::new(7.0e6, 0.0, 0.0))
                .unwrap();
            w
        };

        const SPLIT: usize = 240;
        const TOTAL: usize = 480;

        let mut a = build();
        for _ in 0..TOTAL {
            a.step(1.0);
        }
        let baseline = bit_snapshot(&a);

        let mut b = build();
        for _ in 0..SPLIT {
            b.step(1.0);
        }
        // After 240 steps the frame pose must **no longer be the identity** (otherwise this test does not test rotation at all).
        let rot = b
            .frames()
            .graph()
            .rotation_in_root(mps_cosmos::frames::FrameId::from_index(1))
            .unwrap();
        assert!(
            (rot.w - 1.0).abs() > 1e-9 || rot.z.abs() > 1e-12,
            "frame must have rotated by step {SPLIT}, got quat ({}, {}, {}, {})",
            rot.x,
            rot.y,
            rot.z,
            rot.w
        );

        let recorded = decode_recording(&encode_as_blob(&b, 1.0, 1)).expect("decode");
        let mut c = build();
        restore_frame(&mut c, &recorded[0]).expect("restore");
        assert_eq!(bit_snapshot(&c), bit_snapshot(&b), "rotating restore exact");

        for _ in 0..(TOTAL - SPLIT) {
            c.step(1.0);
        }
        assert_eq!(
            bit_snapshot(&c),
            baseline,
            "rotating-frame resume must stay bit-identical"
        );
    }

    // ------------------------------------------------------ 4. Reject illegal input

    /// v1/v2 frames have **no** frame segment; "restoring" a frame scope from them would be inventing data.
    #[test]
    fn non_v3_magic_is_rejected() {
        for magic in [RECORDING_MAGIC_V1, RECORDING_MAGIC_V2] {
            let mut blob = vec![1.0, 0.0, f64::from_bits(magic), 0.0, 1.0];
            blob.push(0.0); // event_count
            assert_eq!(
                decode_recording(&blob),
                Err(ReplayError::NotFrameScopeV3 { magic }),
                "v1/v2 frames carry no frame state; guessing is worse than failing"
            );
        }
    }

    /// **The real recording side writes v4 when block frames are present**, and the decoder must accept it.
    ///
    /// This is a regression guard: the test helper used to hard-code `RECORDING_MAGIC_V3`, so the path where "the recording side
    /// upgrades to v4 by content" went entirely untested -- whenever the scenario contains a sector frame, `mps-core` writes
    /// `MPSDR04` and `decode_recording` only accepted v3, so a real recording **could not be replayed at all**. The tests
    /// were all green because the magic was hand-made: the defect hid inside the test's assumption.
    ///
    /// Now the magic is computed by the same rule as `mps-core`, and both cases must decode.
    #[test]
    fn v4_frames_from_a_sector_scene_decode() {
        let (mut w, _) = build_scene();
        let galaxy = mps_cosmos::frames::FrameId::from_index(0);
        w.frames_mut()
            .graph_mut()
            .add_sector(
                galaxy,
                mps_cosmos::sector::SectorLattice::new(53).unwrap(),
                SectorIndex::new(-17, 42, -3),
            )
            .expect("add sector");

        let (scopes, _, _) = w.encode_frame_recording();
        let magic = real_magic_for(&scopes);
        assert_eq!(
            magic,
            mps_cosmos::frame_replay::RECORDING_MAGIC_V4,
            "a sector frame forces v4 (mps-core picks the magic by content)"
        );

        let blob = encode_as_real_blob(&w, 1.0, 1);
        let decoded = decode_recording(&blob).expect("v4 frames must decode");
        assert_eq!(decoded.len(), 1);
        // The decode turns the scope segment into `RecordedFrame`s (frame identity + state); the block metadata is back in
        // the struct fields of `Frame::sector()`, so assert on them rather than on slot indices.
        let sector_frame = decoded[0]
            .frames
            .iter()
            .find(|f| f.sector.is_some())
            .expect("the sector frame must survive decoding");
        assert_eq!(
            sector_frame.sector,
            Some((SectorIndex::new(-17, 42, -3), 53)),
            "chunk identity must survive decoding, not just the coordinates"
        );

        // On the encoding side: the shape of slots 12..16 is an ABI contract.
        let (scopes, _, _) = w.encode_frame_recording();
        let scope = scopes
            .iter()
            .find(|s| s[12] != 0.0)
            .expect("the sector scope in the original encode");
        assert_eq!(scope[12], 54.0, "edge_exp 53 encoded as 54");
        assert_eq!(scope[13], -17.0);
        assert_eq!(scope[14], 42.0);
        assert_eq!(scope[15], -3.0);
    }

    /// With no block frames the recording side still writes v3 (no gratuitous version bump).
    #[test]
    fn plain_scenes_still_record_as_v3() {
        let (w, _) = build_scene();
        let (scopes, _, _) = w.encode_frame_recording();
        assert_eq!(
            real_magic_for(&scopes),
            RECORDING_MAGIC_V3,
            "no sector metadata → v3, so old decoders keep working"
        );
        assert!(decode_recording(&encode_as_real_blob(&w, 1.0, 1)).is_ok());
    }

    // ------------------------------------------------ v5: universe-domain segment

    /// **Domain attribution must live in its own segment and come back exactly.**
    ///
    /// This is the v5 end-to-end guard: a 256-bit index (`2^200` and a negative value) must be byte-identical after
    /// `encode -> blob -> decode -> restore`.
    ///
    /// Why a separate segment: a 96-byte index does not fit the 16-slot scope, and 256 bits can use neither `as f64`
    /// (loses the high bits) nor `f64::from_bits` (a negative two's complement starts with `0xFF` -> NaN).
    #[test]
    fn domain_metadata_survives_the_v5_recording_roundtrip() {
        use mps_cosmos::domain::{DomainIndex, DomainLattice};
        use mps_cosmos::frame_replay::{DOMAIN_SLOTS, RECORDING_MAGIC_V5};

        let (mut w, _) = build_scene();
        let root = mps_cosmos::frames::FrameId::from_index(0);
        // A deliberately "hard" index: a positive value crossing the high 256-bit half + an all-ones negative value (two's complement starting with 0xFF,
        // exactly the kind that becomes a NaN under f64::from_bits).
        let index = DomainIndex::new(
            num_bigint::BigInt::from(1) << 200u32,
            -num_bigint::BigInt::from(1),
            num_bigint::BigInt::from(-3),
        );
        let id = w
            .frames_mut()
            .graph_mut()
            .add_domain(root, DomainLattice::default_domain(), index.clone())
            .expect("add domain");
        let encoded = *w
            .frames()
            .graph()
            .frame(id)
            .unwrap()
            .domain_entry()
            .unwrap()
            .encoded();

        let (scopes, attaches, domains) = w.encode_frame_recording();
        assert_eq!(domains.len(), 1, "one domain frame → one domain entry");
        assert_eq!(domains[0][0], id.index() as f64 + 1.0, "domain frame id");
        assert_eq!(domains[0][2], 1.0, "has index");
        // Every limb must be a "small integer": no possibility of NaN/Inf.
        for half in &domains[0][3..3 + 24] {
            assert!(
                half.is_finite() && *half >= 0.0 && *half <= u32::MAX as f64,
                "each half must be an exact small integer, got {half}"
            );
        }

        // Assemble the v5 blob (a non-empty domain segment means the recording side writes v5).
        let mut blob = vec![1.0, 0.0, f64::from_bits(RECORDING_MAGIC_V5), 1.0, 1.0];
        blob.extend(std::iter::repeat_n(0.0, 1 + LANES_PER_BODY));
        blob.push(0.0); // event_count
        blob.push(scopes.len() as f64);
        for s in &scopes {
            blob.extend_from_slice(s);
        }
        blob.push(attaches.len() as f64);
        for a in &attaches {
            blob.extend_from_slice(a);
        }
        blob.push(domains.len() as f64);
        for d in &domains {
            blob.extend_from_slice(d);
        }

        let decoded = decode_recording(&blob).expect("v5 must decode");
        assert_eq!(decoded.len(), 1);
        assert_eq!(
            decoded[0].domains.len(),
            1,
            "domain entry survives decoding"
        );
        let (bytes, edge_exp, frame) = decoded[0].domains[0];
        assert_eq!(frame, id, "domain frame id survives");
        assert_eq!(edge_exp, 80, "edge exponent survives");
        assert_eq!(
            bytes,
            Some(encoded),
            "the 96-byte index must survive byte-for-byte (this is why it is not packed as f64)"
        );

        // Restore into a new world: `Frame::domain()` must come back (not just matching coordinates).
        let (mut fresh, _) = build_scene();
        mps_cosmos::frame_replay::restore_frame(&mut fresh, &decoded[0]).expect("restore");
        let restored = fresh
            .frames()
            .graph()
            .frame(id)
            .expect("domain frame must be re-created")
            .domain_entry()
            .expect("domain identity must survive the round-trip, not just the coordinates");
        assert_eq!(restored.encoded(), &encoded, "restored index bytes");
        assert_eq!(restored.edge_exp(), 80);

        assert_eq!(DOMAIN_SLOTS, 27, "1 id + 1 edge + 1 flag + 24 halves");
    }

    /// **A non-integer / out-of-range limb in the domain segment must be rejected** rather than decoded into an index that "looks legal".
    #[test]
    fn corrupt_domain_halves_are_rejected() {
        use mps_cosmos::frame_replay::{DOMAIN_SLOTS, RECORDING_MAGIC_V5};

        let bad_cases: [fn(&mut [f64; DOMAIN_SLOTS]); 3] = [
            // the limb has a fractional part
            |d| d[3] = 1.5,
            // the limb exceeds u32
            |d| d[3] = 4294967296.0,
            // the limb is NaN
            |d| d[3] = f64::NAN,
        ];
        for mutate in bad_cases {
            let mut domain = [0.0f64; DOMAIN_SLOTS];
            domain[0] = 2.0; // frame id 1
            domain[1] = 81.0; // edge_exp 80
            domain[2] = 1.0;
            mutate(&mut domain);

            let mut blob = vec![1.0, 0.0, f64::from_bits(RECORDING_MAGIC_V5), 0.0, 1.0];
            blob.push(0.0); // event_count
            blob.push(0.0); // scope_count
            blob.push(0.0); // attach_count
            blob.push(1.0); // domain_count
            blob.extend_from_slice(&domain);

            assert!(
                matches!(
                    decode_recording(&blob),
                    Err(ReplayError::CorruptSlot { section: "domain" })
                ),
                "a corrupt half must be rejected, not silently reinterpreted"
            );
        }
    }

    #[test]
    fn truncated_and_corrupt_blobs_are_rejected() {
        // An empty blob.
        assert!(matches!(
            decode_recording(&[]),
            Err(ReplayError::Truncated { .. })
        ));
        // Only a header, claiming 1 frame but with nothing after it.
        assert!(matches!(
            decode_recording(&[1.0, 0.0]),
            Err(ReplayError::Truncated { .. })
        ));
        // A negative scope count: not a legal count.
        let mut blob = vec![1.0, 0.0, f64::from_bits(RECORDING_MAGIC_V3), 0.0, 1.0, 0.0];
        blob.push(-1.0);
        assert_eq!(
            decode_recording(&blob),
            Err(ReplayError::CorruptSlot { section: "scope" })
        );
        // scope count is 1 but the 12 slots are missing.
        let mut blob = vec![1.0, 0.0, f64::from_bits(RECORDING_MAGIC_V3), 0.0, 1.0, 0.0];
        blob.push(1.0);
        assert!(matches!(
            decode_recording(&blob),
            Err(ReplayError::Truncated { .. })
        ));
    }

    /// A forged parent (a parent id >= its own id) must not be silently accepted: topology dependencies require the parent to exist first.
    #[test]
    fn forged_parent_is_rejected() {
        let (w, _) = build_scene();
        let mut recorded = decode_recording(&encode_as_blob(&w, 1.0, 2)).expect("decode");
        // Change the parent of galaxy (id 1) to the non-existent id 9.
        recorded[0].frames[1].parent = Some(mps_cosmos::frames::FrameId::from_index(9));
        let mut target = build_scene().0;
        assert_eq!(
            restore_frame(&mut target, &recorded[0]),
            Err(ReplayError::FrameGraph(FrameError::UnknownParent))
        );
    }

    /// A recording claiming a chain **one frame past the depth budget** must be rejected at the graph
    /// boundary, not half-restored into a chain the walk loops could spin on.
    ///
    /// This is the trust-boundary case of the depth guards (`root_of`, `is_ancestor`,
    /// `position_in_root`, `rotation_in_root` all cap their parent walks at `MAX_FRAME_DEPTH` hops):
    /// a recording or archive can claim a topology the constructors would refuse, and the restore
    /// path has to answer with `DepthExceeded` instead of building it. The public constructors refuse
    /// an over-deep chain themselves (`add_child` checks the budget), so a forged recording is the
    /// **only** way to bring one to the door - which is exactly why it must be tested here.
    #[test]
    fn over_deep_recording_is_rejected_at_the_graph_boundary() {
        let mut w = frame_world(OrbitIntegration::Verlet);
        // Forge 9 entries: a root + 8 children, so the last child sits at depth 8 = budget + 1.
        // Scope layout (`SCOPE_SLOTS = 16`): [0] id+1, [1] parent+1 (`0` = root), [2..5] origin,
        // [5..9] quaternion, [9..12] omega, [12] edge_exp+1, [13..16] sector index.
        let mut slots: Vec<f64> = Vec::new();
        for id in 0..=8u32 {
            let mut s = [0.0f64; SCOPE_SLOTS];
            s[0] = id as f64 + 1.0;
            s[1] = id as f64; // child `id` hangs off frame `id-1`; the root encodes 0
            s[2] = 1.0; // a finite origin x
            s[8] = 1.0; // quaternion w = 1 (a non-degenerate orientation)
            slots.extend_from_slice(&s);
        }
        assert_eq!(
            mps_cosmos::frame_replay::restore_from_slots(&mut w, &slots, &[]),
            Err(ReplayError::FrameGraph(FrameError::DepthExceeded)),
            "one frame past the budget must be rejected, not restored"
        );
        // The rejection stops at the boundary: the 8 legal frames stay, the over-deep one never lands.
        assert_eq!(
            w.frames().graph().len(),
            8,
            "the restore stops at the depth boundary instead of building an over-deep chain"
        );
    }

    /// The slot-count constant must agree on both sides (`SCOPE_SLOTS` is 16 in `mps-core`).
    #[test]
    fn slot_counts_match_the_documented_layout() {
        assert_eq!(
            SCOPE_SLOTS, 16,
            "scope: id + parent + origin3 + quat4 + omega3 + edge_exp + sector3"
        );
    }

    /// **Block metadata must survive the recording round trip** (v4).
    ///
    /// This guards the class of defect where "losing metadata turns no numeric test red": without restoring the block identity
    /// the dynamics stay bit-identical (the origin is copied exactly), but `Frame::sector()` disappears and the host's load/unload
    /// by block stops working. So identity must be asserted explicitly instead of only comparing numbers.
    ///
    #[test]
    fn sector_chunk_metadata_survives_the_recording_roundtrip() {
        let (mut w, _) = build_scene();
        // Build a block under the root frame (a negative index, exercising two's complement / sign).
        let galaxy = mps_cosmos::frames::FrameId::from_index(0);
        let lattice = mps_cosmos::sector::SectorLattice::new(53).unwrap();
        let chunk = SectorIndex::new(-17, 42, -3);
        let id = w
            .frames_mut()
            .graph_mut()
            .add_sector(galaxy, lattice, chunk)
            .expect("add sector");
        assert_eq!(
            w.frames().graph().frame(id).unwrap().sector(),
            Some((chunk, 53))
        );

        let (scopes, attaches, _domains) = w.encode_frame_recording();
        // v4: slot 12 of a block frame must be non-zero (`edge_exp + 1`), and 13..16 hold the index.
        let sector_scope = scopes
            .iter()
            .find(|s| s[0] == (id.index() as f64 + 1.0))
            .expect("sector frame in the slot table");
        assert_eq!(sector_scope[12], 54.0, "edge_exp 53 is encoded as 54");
        assert_eq!(sector_scope[13], -17.0);
        assert_eq!(sector_scope[14], 42.0);
        assert_eq!(sector_scope[15], -3.0);

        // Round trip: restore into a new world (same scenario) and the block identity must come back.
        let flat_scopes: Vec<f64> = scopes.iter().flatten().copied().collect();
        let flat_attaches: Vec<f64> = attaches.iter().flatten().copied().collect();
        let (mut fresh, _) = build_scene();
        // The target world has frames 0..2 first, so the block frame's id may not exist -> restore creates it (as a plain
        // frame), and `set_sector` then writes the identity back.
        mps_cosmos::frame_replay::restore_from_slots(&mut fresh, &flat_scopes, &flat_attaches)
            .expect("restore");
        assert_eq!(
            fresh.frames().graph().frame(id).unwrap().sector(),
            Some((chunk, 53)),
            "chunk identity must survive the round-trip, not just the coordinates"
        );
    }

    /// **Export -> restore -> export again must be byte-identical** (replay idempotence).
    ///
    /// This came out of the JNI fixture: if `set_rotation` normalises a quaternion that is numerically the identity into
    /// `None`, re-exporting writes the `+0.0` of `Rotation::IDENTITY` while the original may have been
    /// `-0.0` -- same value, different bits, exactly the hardest kind of deviation to find.
    #[test]
    fn export_restore_reexport_is_byte_identical() {
        use mps_cosmos::frame_replay::ATTACH_SLOTS;

        let (mut w, _) = build_scene();
        // Add the two states specific to the Java fixture: a frame that **has rotated** + a second tree.
        // Testing only the simple scenario would miss both paths (that is exactly how the JNI fixture caught the deviation).
        {
            let root = mps_cosmos::frames::FrameId::from_index(0);
            w.frames_mut()
                .graph_mut()
                .add_child_spinning(root, Offset::ZERO, None, Vector::new(0.0, 0.0, 1.0))
                .unwrap();
            w.frames_mut().graph_mut().add_root();
        }
        for _ in 0..10 {
            w.step(1.0);
        }
        // The frame pose really did rotate (otherwise this test does not test the rotation path).
        let spun = mps_cosmos::frames::FrameId::from_index(3);
        let rot = w.frames().graph().rotation_in_root(spun).unwrap();
        assert!(
            (rot.w - 1.0).abs() > 1e-9 || rot.z.abs() > 1e-12,
            "spinning frame must have turned before the round-trip"
        );
        let (scopes_a, attaches_a, _) = w.encode_frame_recording();
        let flat_scopes: Vec<f64> = scopes_a.iter().flatten().copied().collect();
        let flat_attaches: Vec<f64> = attaches_a.iter().flatten().copied().collect();

        mps_cosmos::frame_replay::restore_from_slots(&mut w, &flat_scopes, &flat_attaches)
            .expect("restore into itself");

        let (scopes_b, attaches_b, _) = w.encode_frame_recording();
        assert_eq!(scopes_a.len(), scopes_b.len(), "frame count unchanged");
        for (i, (a, b)) in scopes_a.iter().zip(scopes_b.iter()).enumerate() {
            for lane in 0..SCOPE_SLOTS {
                assert_eq!(
                    a[lane].to_bits(),
                    b[lane].to_bits(),
                    "scope {i} lane {lane} changed on round-trip: {} vs {}",
                    a[lane],
                    b[lane]
                );
            }
        }
        for (i, (a, b)) in attaches_a.iter().zip(attaches_b.iter()).enumerate() {
            for lane in 0..ATTACH_SLOTS {
                assert_eq!(
                    a[lane].to_bits(),
                    b[lane].to_bits(),
                    "attach {i} lane {lane} changed on round-trip"
                );
            }
        }
    }

    /// `kind = 4` in the recording (re-attaching across frames) must be decoded by the replayer (section 5).
    ///
    /// It is **not** required for a restore (`attaches` already carries "which frame it is in"), but it is
    /// the only explanation of "why the trajectory turns here" -- capture is a discrete state change, and the pose alone does not
    /// reveal the reason. So the recording writes it and the replayer reads it: that chain must work.
    #[test]
    fn frame_change_events_are_decoded() {
        // Hand-assemble one v3 blob: 0 scopes/attaches, with one kind=4 event in the event segment.
        let body_handle: u64 = 0x00AB_CDEF_1234;
        let new_frame: u32 = 7;
        let blob = vec![
            1.0, // frame_count
            0.0, // dropped
            f64::from_bits(RECORDING_MAGIC_V3),
            0.0,                         // body_count
            1.0,                         // dt
            1.0,                         // event_count
            4.0,                         // kind = frame-change
            f64::from_bits(body_handle), // handle (bits preserved)
            (new_frame as f64) + 1.0,    // new frame id (+1 encoding)
            0.0,                         // reserved
            0.0,                         // reserved
            0.0,                         // scope_count
            0.0,                         // attach_count
        ];
        debug_assert_eq!(blob.len(), 13);

        let rec = decode_recording(&blob).expect("decode");
        assert_eq!(rec.len(), 1);
        assert_eq!(
            rec[0].frame_changes,
            vec![mps_cosmos::frame_replay::FrameChange {
                packed_handle: body_handle,
                new_frame: mps_cosmos::frames::FrameId::from_index(new_frame),
            }],
            "kind=4 must surface as a typed FrameChange"
        );
        // This frame has no frame segment and no binding segment (this blob carries only the event).
        assert!(rec[0].frames.is_empty());
        assert!(rec[0].attaches.is_empty());
    }

    /// `kind = 4` but the new-frame-id slot is 0 (the encoding's "none") -> corrupted, not a legal re-attachment.
    #[test]
    fn frame_change_with_missing_target_frame_is_corrupt() {
        let mut blob = vec![
            1.0,
            0.0,
            f64::from_bits(RECORDING_MAGIC_V3),
            0.0,
            1.0,
            1.0,
            4.0,
            f64::from_bits(1u64),
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
        ];
        assert_eq!(
            decode_recording(&blob),
            Err(ReplayError::CorruptSlot { section: "event" })
        );
        // With a legal id it decodes.
        blob[8] = 2.0;
        assert!(decode_recording(&blob).is_ok());
    }

    // ------------------------------------------------ v5 fast path

    /// **The fast path must fill in the domain segment explicitly**, otherwise domain attribution is silently lost.
    ///
    /// `restore_from_slots` takes only the scope/attach segments -- that is the published ABI shape. The domain segment is in
    /// the third, so a host calling only it gets a world whose dynamics are bit-identical but whose
    /// `Frame::domain()` becomes `None` (load/unload by domain stops working), **with no error**.
    ///
    /// This test first proves "it is lost", then that "adding `restore_domains_from_slots` brings it back".
    #[test]
    fn quick_path_drops_domains_unless_restored_explicitly() {
        use mps_cosmos::domain::{DomainIndex, DomainLattice};
        use mps_cosmos::frame_replay::restore_domains_from_slots;

        let (mut w, _) = build_scene();
        let root = mps_cosmos::frames::FrameId::from_index(0);
        let index = DomainIndex::new(1, -2, 3);
        let dom = w
            .frames_mut()
            .graph_mut()
            .add_domain(root, DomainLattice::default_domain(), index.clone())
            .expect("add domain");
        let encoded = *w
            .frames()
            .graph()
            .frame(dom)
            .unwrap()
            .domain_entry()
            .unwrap()
            .encoded();

        let (scopes, attaches, domains) = w.encode_frame_recording();
        assert_eq!(domains.len(), 1, "one domain entry to carry");
        let flat_scopes: Vec<f64> = scopes.iter().flatten().copied().collect();
        let flat_attaches: Vec<f64> = attaches.iter().flatten().copied().collect();
        let flat_domains: Vec<f64> = domains.iter().flatten().copied().collect();

        // 1) Only scope/attach: domain attribution is **lost** (and no error is raised).
        let (mut quick, _) = build_scene();
        mps_cosmos::frame_replay::restore_from_slots(&mut quick, &flat_scopes, &flat_attaches)
            .expect("restore scopes");
        let dom_frame = quick
            .frames()
            .graph()
            .ids()
            .find(|id| id.index() > 2)
            .expect("the domain frame was created as a plain child");
        assert!(
            quick
                .frames()
                .graph()
                .frame(dom_frame)
                .unwrap()
                .domain_entry()
                .is_none(),
            "the quick path alone silently drops the domain identity"
        );

        // 2) Add the domain segment: identity comes back.
        restore_domains_from_slots(&mut quick, &flat_domains).expect("restore domains");
        let restored = quick
            .frames()
            .graph()
            .frame(dom)
            .expect("domain frame")
            .domain_entry()
            .expect("domain identity must come back after the explicit call");
        assert_eq!(restored.encoded(), &encoded, "index bytes");
        assert_eq!(
            mps_cosmos::domain::DomainIndex::from_bytes(restored.encoded()),
            index
        );

        // 3) A slot count that is not a multiple of 27 -> error, no guessing.
        assert!(matches!(
            restore_domains_from_slots(&mut quick, &[0.0; 26]),
            Err(ReplayError::CorruptSlot { section: "domain" })
        ));
    }

    /// **"A domain frame without an index" must not become domain zero** (the semantics of `has_index == 0`).
    ///
    /// The writer writes `slot[2] = 0.0` for "no index" and `1.0` for "has an index". Early decoding read
    /// `0` as `[0u8; 96]`, and an all-zero index is a **legal domain number** -- so "no index" turned into
    /// "in domain (0,0,0)" out of nowhere after a replay. The dynamics stay bit-identical so it never errors; it just makes
    /// load/unload by domain sprout an extra domain.
    ///
    /// It also pins that "restore into an empty world" and "restore into a world with existing domains" agree: `None` must
    /// **clear** the target's previous attribution rather than keep it.
    #[test]
    fn domain_entry_without_index_clears_instead_of_inventing_origin() {
        use mps_cosmos::domain::DomainIndex;
        use mps_cosmos::frame_replay::{DOMAIN_SLOTS, restore_domains_from_slots};

        let (mut w, _) = build_scene();
        let target_frame = mps_cosmos::frames::FrameId::from_index(2);

        // Give that frame a **real** domain in the target world first; later we verify that `None` clears it.
        w.frames_mut()
            .graph_mut()
            .set_domain(target_frame, DomainIndex::new(9, 8, 7), 80);

        // Hand-build a slot for "a domain frame without an index": frame id, edge_exp+1, has_index=0.
        let mut slots = [0.0f64; DOMAIN_SLOTS];
        slots[0] = target_frame.index() as f64 + 1.0; // id_slot uses the +1 encoding
        slots[1] = 81.0; // edge_exp 80
        slots[2] = 0.0; // no index

        restore_domains_from_slots(&mut w, &slots).expect("a null-index entry is legal");

        let after = w
            .frames()
            .graph()
            .frame(target_frame)
            .expect("frame exists");
        assert!(
            after.domain().is_none(),
            "a null-index entry must CLEAR the domain, not invent origin (0,0,0); \
             got {:?}",
            after.domain()
        );
    }

    /// **`frame_id = 0` in the attach segment is corruption, not "the root frame"**.
    ///
    /// In the `frame_id+1` encoding `0` means "carries no frame", while every entry of this table is a **framed body**
    /// binding -- such a body should never appear here. Early decoding used `saturating_sub(1)`, so a corrupted
    /// blob silently attached the rigid body to frame 0 (the root frame): a body that should be at 1e26 m was interpreted
    /// as a root-frame coordinate, all in-frame precision was lost, and the dynamics kept running with no error.
    #[test]
    fn attach_with_zero_frame_id_is_corrupt_not_root() {
        use mps_cosmos::frame_replay::{ATTACH_SLOTS, ReplayError, restore_from_slots};

        let (mut w, _) = build_scene();
        let (scopes, attaches, _domains) = w.encode_frame_recording();
        assert!(!attaches.is_empty(), "the scene has framed bodies");
        let flat_scopes: Vec<f64> = scopes.iter().flatten().copied().collect();
        let mut flat_attaches: Vec<f64> = attaches.iter().flatten().copied().collect();

        // Normal case: it decodes.
        restore_from_slots(&mut w, &flat_scopes, &flat_attaches).expect("baseline restores");

        // Change the first attach's frame slot to 0 (= "no frame").
        flat_attaches[1] = 0.0;
        assert_eq!(
            flat_attaches.len() % ATTACH_SLOTS,
            0,
            "sanity: the flat buffer is a whole number of entries"
        );
        let err = restore_from_slots(&mut w, &flat_scopes, &flat_attaches)
            .expect_err("frame_id 0 in the attach section must be rejected");
        assert!(
            matches!(err, ReplayError::CorruptSlot { section: "attach" }),
            "expected a corrupt-attach error, got {err:?} \
             (a `saturating_sub(1)` would silently attach the body to the root frame)"
        );
    }
}
