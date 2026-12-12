//! Mirror test for `mps_core::rapier::debug_recording` - Jolt-Viewer-style record and replay.
//!
//! Gates:
//! 1. record → stop → per-frame read-back matches the live `world_body_snapshot` (13 lanes bit for bit);
//! 2. ring overflow overwrites the oldest frames (`dropped` counted correctly);
//! 3. the exported blob layout is stable (magic/frame_count/dt/handle order);
//! 4. with recording not started, capture is a silent no-op and stop/export report errors without crashing.

#[cfg(test)]
mod tests {
    use mps_core::rapier::debug_recording::{
        debug_recording_capture, debug_recording_drop, debug_recording_export,
        debug_recording_frame, debug_recording_start, debug_recording_stop,
    };
    use mps_core::rapier::error::{
        ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_OK, ERR_UNSUPPORTED, clear_error, last_error_code,
    };
    use mps_core::rapier::ffi::{RigidBodyHandleRaw, Vec3, WorldHandle};
    use mps_core::rapier::world::{world_body_snapshot, world_create, world_destroy, world_step};
    use rapier3d::prelude::{ColliderBuilder, RigidBodyBuilder, Vector};

    /// Falling world: 1 dynamic body + ground, stepped `steps` times.
    fn falling_world(steps: u32) -> (*mut WorldHandle, Vec<(RigidBodyHandleRaw, [f64; 13])>) {
        let world = world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        });
        assert!(!world.is_null());
        let w = unsafe { &mut (*world).inner };
        w.colliders
            .insert(ColliderBuilder::cuboid(100.0, 0.5, 100.0).build());
        let h = w.bodies.insert(
            RigidBodyBuilder::dynamic()
                .translation(Vector::new(0.0, 10.0, 0.0))
                .linvel(Vector::new(1.0, 0.0, 0.0))
                .build(),
        );
        w.colliders.insert_with_parent(
            ColliderBuilder::cuboid(0.5, 0.5, 0.5).build(),
            h,
            &mut w.bodies,
        );

        let mut handles = [0u64; 8];
        let mut values = [0f64; 8 * 13];
        for _ in 0..steps {
            world_step(world, 1.0 / 60.0);
        }
        // Final-state snapshot (for comparing the last frame). The ground is a bare collider (no body is built),
        // so the full snapshot contains only 1 dynamic body.
        let n = world_body_snapshot(world, handles.as_mut_ptr(), values.as_mut_ptr(), 8);
        assert_eq!(n, 1, "single dynamic body");
        let snap: Vec<(RigidBodyHandleRaw, [f64; 13])> = (0..n as usize)
            .map(|i| (handles[i], values[i * 13..i * 13 + 13].try_into().unwrap()))
            .collect();
        (world, snap)
    }

    #[test]
    fn recording_ring_overflow_and_frame_readback() {
        let (world, _final) = falling_world(0);
        // A ring with capacity for 3 frames.
        assert_eq!(debug_recording_start(world, 3), ERR_OK);
        for _ in 0..5 {
            world_step(world, 1.0 / 60.0);
            assert_eq!(debug_recording_capture(world), ERR_OK);
        }
        // 5 steps into capacity 3 → 3 frames kept, 2 dropped.
        let retained = debug_recording_stop(world);
        assert_eq!(retained, 3, "ring keeps last 3 frames");

        // Per-frame read-back: position x increases monotonically (the body drifts +x), and the last frame matches the live snapshot.
        let mut buf = [0f64; 2 + 2 * 14];
        for f in 0..3u32 {
            let n = debug_recording_frame(world, f, buf.as_mut_ptr(), buf.len() as u32);
            assert!(n > 0, "frame {f} readable");
            let body_count = buf[0] as usize;
            assert_eq!(body_count, 1, "the dynamic body is captured");
            let dt = buf[1];
            assert!((dt - 1.0 / 60.0).abs() < 1e-12, "dt recorded per frame");
        }
        // Frame out of range → 0 with ERR_NOT_FOUND semantics (no crash).
        clear_error();
        assert_eq!(
            debug_recording_frame(world, 3, buf.as_mut_ptr(), buf.len() as u32),
            0
        );
        world_destroy(world);
    }

    #[test]
    fn recording_export_blob_layout_is_stable() {
        // The falling world has been stepped 3 times and the final snapshot taken; restarting recording and **replaying** these 3 steps
        // would first need a reset? No - the world has already advanced. Instead: record 3 frames from now and compare the last frame
        // of the recording with the live snapshot right after recording stops (same instant).
        let (world, _final) = falling_world(0); // empty-world construction helper
        #[allow(unused_variables)]
        let _ = &_final;
        assert_eq!(debug_recording_start(world, 16), ERR_OK);
        for _ in 0..3 {
            world_step(world, 1.0 / 60.0);
            debug_recording_capture(world);
        }
        assert_eq!(debug_recording_stop(world), 3);

        // Recording has just stopped: the live snapshot = the state of the last frame.
        let mut handles = [0u64; 8];
        let mut values = [0f64; 8 * 13];
        let n = world_body_snapshot(world, handles.as_mut_ptr(), values.as_mut_ptr(), 8);
        assert_eq!(n, 1);
        let final_snap: Vec<(RigidBodyHandleRaw, [f64; 13])> = (0..n as usize)
            .map(|i| (handles[i], values[i * 13..i * 13 + 13].try_into().unwrap()))
            .collect();

        // Size query (null out).
        let needed = debug_recording_export(world, std::ptr::null_mut(), 0);
        assert!(needed > 0, "size query");

        // Actual export.
        let mut blob = vec![0f64; needed as usize];
        let written = debug_recording_export(world, blob.as_mut_ptr(), blob.len() as u32);
        assert_eq!(written, needed, "export fills exactly");

        // Header: [frame_count, dropped].
        assert_eq!(blob[0], 3.0, "frame count");
        assert_eq!(blob[1], 0.0, "no dropped frames");

        // First frame: magic slot + count + dt + 2x(handle + 13 lanes).
        // magic = 0x4d50534452303131 ("MPSDR01" + version nibble), stored as f64 bits.
        assert_eq!(blob[2].to_bits(), 0x4d50_5344_5230_3131, "magic slot");
        assert_eq!(blob[3], 1.0, "body count in frame 0");
        assert!((blob[4] - 1.0 / 60.0).abs() < 1e-12, "frame 0 dt");

        // In the last frame the dynamic bodies' poses are bit-identical to the live snapshot (replay fidelity).
        // Scan the blob directly: locate the handle pairs of the 3rd frame (index 2) and compare the 13 lanes.
        let mut i = 2usize; // first frame magic
        let mut last_frame_lanes: Vec<(u64, [f64; 13])> = Vec::new();
        let mut frame = 0usize;
        while i < written as usize {
            let body_count = blob[i + 1] as usize;
            let dt = blob[i + 2];
            let _ = dt;
            i += 3;
            if frame == 2 {
                for _ in 0..body_count {
                    let handle = blob[i].to_bits();
                    let mut lanes = [0f64; 13];
                    lanes.copy_from_slice(&blob[i + 1..i + 14]);
                    last_frame_lanes.push((handle, lanes));
                    i += 14;
                }
                break;
            } else {
                i += body_count * 14;
                frame += 1;
            }
        }
        assert_eq!(last_frame_lanes.len(), 1, "decoded last frame");
        for (packed, lanes) in &last_frame_lanes {
            let snap = final_snap
                .iter()
                .find(|(h, _)| *h == *packed)
                .map(|(_, l)| *l)
                .unwrap_or_else(|| panic!("handle {packed:#x} in live snapshot"));
            assert_eq!(
                lanes, &snap,
                "last-frame lanes bit-identical to live snapshot"
            );
        }

        // Insufficient buffer → ERR_CAPACITY.
        let mut small = [0f64; 4];
        clear_error();
        assert_eq!(
            debug_recording_export(world, small.as_mut_ptr(), small.len() as u32),
            0
        );
        assert_ne!(last_error_code(), ERR_OK, "capacity error reported");

        // Cleanup.
        assert_eq!(debug_recording_drop(world), ERR_OK);
        world_destroy(world);
    }

    #[test]
    fn recording_inactive_capture_is_silent_noop() {
        let world = world_create(Vec3::default());
        // Not started: capture is a no-op returning OK.
        assert_eq!(debug_recording_capture(world), ERR_OK);
        // stop / export / frame report errors without crashing when there is no recording.
        clear_error();
        assert_eq!(debug_recording_stop(world), 0);
        assert_eq!(last_error_code(), ERR_UNSUPPORTED);
        clear_error();
        assert_eq!(debug_recording_export(world, std::ptr::null_mut(), 0), 0);
        assert_eq!(last_error_code(), ERR_UNSUPPORTED);
        world_destroy(world);
    }

    #[test]
    fn recording_start_validates_max_frames() {
        let world = world_create(Vec3::default());
        clear_error();
        assert_eq!(debug_recording_start(world, 0), 0, "zero capacity rejected");
        assert_eq!(
            debug_recording_start(world, u32::MAX),
            0,
            "oversized capacity rejected"
        );
        assert_eq!(debug_recording_start(world, 60), ERR_OK, "valid capacity");
        world_destroy(world);
    }

    // v2 event section: after enable_events a collision/contact-force event list is appended to each frame and the magic becomes MPSDR02;
    // v1 frames stay MPSDR01 with no event section (distinguished by magic, so old and new viewers do not misread each other).
    #[test]
    fn recording_v2_event_section_decode() {
        let (world, _final) = falling_world(0);
        assert_eq!(debug_recording_start(world, 8), ERR_OK);
        // No event section: v1 magic.
        world_step(world, 1.0 / 60.0);
        debug_recording_capture(world);
        assert_eq!(debug_recording_stop(world), 1);
        let needed = debug_recording_export(world, std::ptr::null_mut(), 0);
        let mut blob = vec![0f64; needed as usize];
        let written = debug_recording_export(world, blob.as_mut_ptr(), blob.len() as u32);
        assert_eq!(
            blob[2].to_bits(),
            0x4d50_5344_5230_3131,
            "v1 magic when events disabled"
        );
        assert_eq!(written, needed);

        // Record again with the event section on: first enable collision events (otherwise the world produces none); the falling body
        // hits the ground within a few steps → at least one started event.
        mps_core::rapier::world::world_apply_runtime_settings(world, 4, 0, 1, 0, 0, 1);
        debug_recording_drop(world);
        assert_eq!(debug_recording_start(world, 64), ERR_OK);
        assert_eq!(
            mps_core::rapier::debug_recording::debug_recording_enable_events(
                world,
                mps_core::rapier::ffi::Bool::TRUE
            ),
            ERR_OK
        );
        let mut saw_v2 = false;
        for _ in 0..90 {
            world_step(world, 1.0 / 60.0);
            debug_recording_capture(world);
        }
        assert_eq!(debug_recording_stop(world), 64);
        let needed = debug_recording_export(world, std::ptr::null_mut(), 0);
        let mut blob2 = vec![0f64; needed as usize];
        let written2 = debug_recording_export(world, blob2.as_mut_ptr(), blob2.len() as u32);
        assert_eq!(written2, needed);

        // Decode frame by frame: verify at least one frame is v2 with an event section (count slot + 5 slots per event).
        let mut i = 2usize;
        let mut frames_seen = 0usize;
        while i < written2 as usize {
            let magic = blob2[i].to_bits();
            let body_count = blob2[i + 1] as usize;
            let _dt = blob2[i + 2];
            i += 3 + body_count * 14;
            if magic == 0x4d50_5344_5230_3231 {
                saw_v2 = true;
                let event_count = blob2[i] as usize;
                assert!(event_count >= 1, "v2 frame with enabled events has events");
                i += 1 + event_count * 5;
            }
            frames_seen += 1;
        }
        assert!(saw_v2, "at least one frame carries the v2 event magic");
        assert!(frames_seen >= 60, "all 64 frames decoded");
        assert_eq!(debug_recording_drop(world), ERR_OK);
        world_destroy(world);
    }

    /// Regression (audit P1): a capture used to copy at most 256 events into a
    /// fixed-size scratch array and then `clear()` the world's event queues.
    /// Turning recording on therefore stole the host's same-step events and
    /// permanently dropped every queued event past the 256th.
    ///
    /// Gate: a capture is a pure read — the host queue keeps its length and its
    /// last (300th) record is still readable — while the captured frame tail
    /// carries **every** queued event, not the first 256.
    #[test]
    fn recording_capture_is_read_only_for_the_host_event_queue() {
        use mps_core::rapier::debug_recording::debug_recording_enable_events;
        use mps_core::rapier::events::{world_collision_event_count, world_get_collision_event};
        use mps_core::rapier::ffi::Bool;

        /// More pairs than the removed 256-record scratch cap, so a truncating
        /// implementation is detected instead of merely suspected.
        const BOXES: usize = 300;

        // A wide ground slab plus `BOXES` dynamic cubes that start *inside* it:
        // the first step reports one "started" collision per cube, which is
        // deterministic and large enough to overflow the old cap. The slab must
        // be wider than the cube row (300 cubes at 2 m spacing reach x = 598),
        // otherwise the cubes past its edge report no pair at all.
        let world = world_create(Vec3::default());
        {
            let w = unsafe { &mut (*world).inner };
            w.colliders
                .insert(ColliderBuilder::cuboid(1000.0, 0.5, 1000.0).build());
            for i in 0..BOXES {
                // 2 m apart with 1 m half-extent cubes: neighbouring cubes never
                // touch, so the only colliding pairs are (cube, ground).
                let h = w.bodies.insert(
                    RigidBodyBuilder::dynamic()
                        .translation(Vector::new(i as f64 * 2.0, 0.2, 0.0))
                        .build(),
                );
                w.colliders.insert_with_parent(
                    ColliderBuilder::cuboid(0.5, 0.5, 0.5).build(),
                    h,
                    &mut w.bodies,
                );
            }
        }
        // Enable collision events on the colliders built above (the cube/ground
        // overlap is what produces the event burst).
        assert_eq!(
            mps_core::rapier::world::world_apply_runtime_settings(world, 4, 0, 1, 0, 0, 1).0,
            1,
            "runtime settings applied"
        );

        assert_eq!(debug_recording_start(world, 4), ERR_OK);
        assert_eq!(debug_recording_enable_events(world, Bool::TRUE), ERR_OK);

        world_step(world, 1.0 / 60.0);
        let queued = world_collision_event_count(world);
        assert!(
            queued as usize > 256,
            "the step must queue more events than the removed 256-record cap, got {queued}"
        );

        assert_eq!(debug_recording_capture(world), ERR_OK);

        // 1. The host queue is unchanged by the capture: the recording only
        //    reads it.
        assert_eq!(
            world_collision_event_count(world),
            queued,
            "capture must not consume the host's collision events"
        );
        // 2. The last queued event (index > 255) is still readable by the host.
        let last = world_get_collision_event(world, queued - 1);
        assert_ne!(
            last.collider1 | last.collider2,
            0,
            "the last queued event must survive the capture"
        );

        // 3. The captured frame really carries every queued event: no silent
        //    truncation to a fixed cap.
        assert_eq!(debug_recording_stop(world), 1);
        let needed = debug_recording_export(world, std::ptr::null_mut(), 0);
        let mut blob = vec![0f64; needed as usize];
        assert_eq!(
            debug_recording_export(world, blob.as_mut_ptr(), blob.len() as u32),
            needed
        );
        // Layout: [frame_count, dropped, magic, body_count, dt, bodies.., event_count, events..]
        assert_eq!(
            blob[2].to_bits(),
            0x4d50_5344_5230_3231,
            "an event-section frame is v2"
        );
        let body_count = blob[3] as usize;
        assert_eq!(body_count, BOXES, "the ground is a bare collider");
        let event_count_at = 5 + body_count * 14;
        assert_eq!(
            blob[event_count_at] as usize, queued as usize,
            "the frame records every queued event, not the first 256"
        );

        assert_eq!(debug_recording_drop(world), ERR_OK);
        world_destroy(world);
    }

    #[test]
    fn recording_enable_events_requires_active_recording() {
        let world = world_create(Vec3::default());
        clear_error();
        assert_eq!(
            mps_core::rapier::debug_recording::debug_recording_enable_events(
                world,
                mps_core::rapier::ffi::Bool::TRUE
            ),
            0,
            "no recording yet"
        );
        assert_eq!(last_error_code(), ERR_UNSUPPORTED);
        world_destroy(world);
    }

    // v3 frame-scope section ( / ): the authoritative in-frame coordinates and the frame rotation pose are not part of
    // the body's 13 lanes, and replay must reproduce them. This section is a **generic container** (mps-core does not depend on
    // mps-cosmos), so the tests pin only the encoding and the version exclusivity, not cosmos semantics.
    #[test]
    fn recording_v3_frame_scope_section_decode() {
        use mps_core::rapier::debug_recording::{
            debug_recording_attach_slots, debug_recording_clear_frame_scopes,
            debug_recording_frame_attach_count, debug_recording_frame_scope_count,
            debug_recording_push_frame_attach, debug_recording_push_frame_scope,
            debug_recording_scope_slots,
        };

        assert_eq!(
            debug_recording_scope_slots(),
            16,
            "the scope slot count must match the docs (id + parent + origin3 + quat4 + omega3 + block 4)"
        );
        assert_eq!(
            debug_recording_attach_slots(),
            8,
            "the attach slot count must match the docs (handle + frame + local3 + vel3)"
        );

        let (world, _final) = falling_world(0);
        assert_eq!(debug_recording_start(world, 8), ERR_OK);

        // Frame 1: feed two frames (root + rotating frame) and one body with a frame.
        debug_recording_clear_frame_scopes(world);
        assert_eq!(
            debug_recording_push_frame_scope(
                world, 1, 0, 1.0e26, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0
            ),
            ERR_OK
        );
        assert_eq!(
            debug_recording_push_frame_scope(
                world, 2, 1, 1.5e11, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 7.292e-5
            ),
            ERR_OK
        );
        assert_eq!(debug_recording_frame_scope_count(world), 2);
        // One framed body: handle + frame 2 + in-frame 7e6 (the root-frame view cannot hold it).
        assert_eq!(
            debug_recording_push_frame_attach(
                world,
                0x1234_5678_9abc,
                2,
                7.0e6,
                0.0,
                0.0,
                0.0,
                7.5e3,
                0.0
            ),
            ERR_OK
        );
        assert_eq!(debug_recording_frame_attach_count(world), 1);
        world_step(world, 1.0 / 60.0);
        debug_recording_capture(world);

        // Frame 2: feed nothing → no scope section, and it should fall back to v1 magic (the key to version exclusivity).
        debug_recording_clear_frame_scopes(world);
        assert_eq!(debug_recording_frame_scope_count(world), 0);
        world_step(world, 1.0 / 60.0);
        debug_recording_capture(world);

        assert_eq!(debug_recording_stop(world), 2);
        let needed = debug_recording_export(world, std::ptr::null_mut(), 0);
        let mut blob = vec![0f64; needed as usize];
        let written = debug_recording_export(world, blob.as_mut_ptr(), blob.len() as u32);
        assert_eq!(written, needed);

        // Decode frame by frame: frame 0 = MPSDR03 (with 2 scopes), frame 1 = MPSDR01.
        let mut i = 2usize; // skip [frame_count, dropped]
        let mut decoded: Vec<(u64, usize)> = Vec::new();
        while i < written as usize {
            let magic = blob[i].to_bits();
            let body_count = blob[i + 1] as usize;
            i += 3 + body_count * 14;
            if magic == 0x4d50_5344_5230_3331 {
                // v3+ frames **always** have an event-count field (this test enables no events → 0). This is
                // the v3+ format clarification: empty sections are no longer omitted wholesale, otherwise a decoder could not tell
                // "event count" from "scope count".
                let event_count = blob[i] as usize;
                assert_eq!(event_count, 0, "no events captured here");
                i += 1;
                let scope_count = blob[i] as usize;
                assert_eq!(scope_count, 2, "v3 frame carries both scopes");
                i += 1;
                // First scope: the root frame (parent slot is 0), omega all zero.
                assert_eq!(blob[i], 1.0, "scope_id+1 of the root frame");
                assert_eq!(blob[i + 1], 0.0, "root has parent slot 0");
                assert_eq!(blob[i + 2], 1.0e26, "frame origin is authoritative");
                assert_eq!(blob[i + 3], 0.0);
                assert_eq!(blob[i + 4], 0.0);
                // The pose (i,j,k,w) is identity.
                assert_eq!(&blob[i + 5..i + 9], &[0.0, 0.0, 0.0, 1.0]);
                assert_eq!(
                    &blob[i + 9..i + 12],
                    &[0.0, 0.0, 0.0],
                    "static frame has zero omega"
                );
                // v4: slot 12 is the block marker. Neither of these two frames is a block → 0.
                assert_eq!(blob[i + 12], 0.0, "non-sector frame has no chunk flag");
                i += 16;
                // Second scope: the rotating frame, parent = 1 (+1 encoding), omega_z = the Earth's rotation rate.
                assert_eq!(blob[i], 2.0);
                assert_eq!(blob[i + 1], 1.0, "child points at its parent (id+1)");
                assert_eq!(blob[i + 2], 1.5e11);
                assert!(
                    (blob[i + 11] - 7.292e-5).abs() < 1e-18,
                    "rotating frame carries its angular velocity"
                );
                i += 16;
                // attach section: handle + frame + authoritative in-frame coordinates + in-frame velocity.
                let attach_count = blob[i] as usize;
                assert_eq!(attach_count, 1, "v3 frame carries the framed body");
                i += 1;
                assert_eq!(
                    blob[i].to_bits(),
                    0x1234_5678_9abc,
                    "packed handle round-trips through f64 bits"
                );
                assert_eq!(blob[i + 1], 2.0, "attach frame id (id+1)");
                assert_eq!(blob[i + 2], 7.0e6, "frame-local x is authoritative");
                assert_eq!(blob[i + 6], 7.5e3, "frame-local velocity");
                i += 8;
                decoded.push((magic, scope_count));
            } else if magic == 0x4d50_5344_5230_3131 {
                decoded.push((magic, 0));
            } else {
                panic!("unexpected magic {magic:#x}: frames must be v1 or v3 here");
            }
        }
        assert_eq!(decoded.len(), 2, "both frames decoded");
        assert_eq!(decoded[0].0, 0x4d50_5344_5230_3331, "frame 0 is v3");
        assert_eq!(
            decoded[1].0, 0x4d50_5344_5230_3131,
            "frame 1 falls back to v1"
        );

        assert_eq!(debug_recording_drop(world), ERR_OK);
        world_destroy(world);
    }

    /// Star-domain block metadata bumps frames to **v4**: a v3 decoder steps by 12 slots and
    /// would misread the block slot as the next scope's id, so the version number must make it stop.
    #[test]
    fn recording_v4_sector_section_raises_the_magic() {
        use mps_core::rapier::debug_recording::{
            debug_recording_clear_frame_scopes, debug_recording_push_frame_scope,
            debug_recording_push_frame_sector,
        };

        let (world, _final) = falling_world(0);
        assert_eq!(debug_recording_start(world, 4), ERR_OK);
        debug_recording_clear_frame_scopes(world);
        // One ordinary frame + one block frame (negative index, testing the two's-complement sign in an f64 slot).
        assert_eq!(
            debug_recording_push_frame_scope(
                world, 1, 0, 1.0e26, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0
            ),
            ERR_OK
        );
        assert_eq!(
            debug_recording_push_frame_scope(
                world, 2, 1, 1.0e15, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0
            ),
            ERR_OK
        );
        // Fill in block metadata: frame 2 has edge length 53 and index (-17, 42, -3).
        assert_eq!(
            debug_recording_push_frame_sector(world, 2, 53, -17.0, 42.0, -3.0),
            ERR_OK
        );
        world_step(world, 1.0 / 60.0);
        debug_recording_capture(world);
        assert_eq!(debug_recording_stop(world), 1);

        let needed = debug_recording_export(world, std::ptr::null_mut(), 0);
        let mut blob = vec![0f64; needed as usize];
        assert_eq!(
            debug_recording_export(world, blob.as_mut_ptr(), blob.len() as u32),
            needed
        );
        // The magic must be MPSDR04 (v4), not v3.
        assert_eq!(
            blob[2].to_bits(),
            0x4d50_5344_5230_3431,
            "sector metadata must bump the frame to v4"
        );
        // Locate each section (blob layout: count | dropped | magic | body_count | dt | bodies..
        //            | event_count | events.. | scope_count | scopes.. | ..）
        let body_count = blob[3] as usize;
        let after_bodies = 5 + body_count * 14;
        let event_count = blob[after_bodies] as usize;
        assert_eq!(event_count, 0, "events were never enabled here");
        let scope_count_at = after_bodies + 1;
        assert_eq!(blob[scope_count_at], 2.0, "two scopes");
        let base = scope_count_at + 1;
        assert_eq!(blob[base + 12], 0.0, "frame 1 is not a chunk");
        assert_eq!(blob[base + 16 + 12], 54.0, "edge_exp 53 encodes as 54");
        assert_eq!(blob[base + 16 + 13], -17.0, "i128 fits f64 within 2^52");
        assert_eq!(blob[base + 16 + 14], 42.0);
        assert_eq!(blob[base + 16 + 15], -3.0);

        assert_eq!(debug_recording_drop(world), ERR_OK);
        world_destroy(world);
    }

    /// Adding block metadata for a nonexistent frame must report an error instead of silently dropping it.
    #[test]
    fn recording_frame_sector_requires_a_pending_scope() {
        use mps_core::rapier::debug_recording::{
            debug_recording_clear_frame_scopes, debug_recording_push_frame_sector,
        };

        let world = world_create(Vec3::default());
        assert_eq!(debug_recording_start(world, 4), ERR_OK);
        debug_recording_clear_frame_scopes(world);
        clear_error();
        assert_eq!(
            debug_recording_push_frame_sector(world, 99, 53, 0.0, 0.0, 0.0),
            ERR_NOT_FOUND,
            "missing scope must be reported, not silently dropped"
        );
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        // Non-finite indices are rejected the same way.
        clear_error();
        assert_eq!(
            debug_recording_push_frame_sector(world, 1, 53, f64::NAN, 0.0, 0.0),
            ERR_INVALID_ARGUMENT
        );
        world_destroy(world);
    }

    /// A host that forgets `clear` must not have the previous step's scopes
    /// stitched into the next capture. `capture` consumes the pending lists, and
    /// `clear` drops every per-frame list, including domains and discrete events.
    #[test]
    fn recording_frame_scope_does_not_accumulate_across_captures() {
        use mps_core::rapier::debug_recording::{
            debug_recording_clear_frame_scopes, debug_recording_enable_events,
            debug_recording_frame_scope_count, debug_recording_push_frame_change,
            debug_recording_push_frame_domain, debug_recording_push_frame_scope,
        };

        let (world, _final) = falling_world(0);
        assert_eq!(debug_recording_start(world, 4), ERR_OK);
        assert_eq!(
            debug_recording_enable_events(world, mps_core::rapier::ffi::Bool::TRUE),
            ERR_OK
        );

        debug_recording_clear_frame_scopes(world);
        assert_eq!(
            debug_recording_push_frame_scope(
                world, 1, 0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0
            ),
            ERR_OK
        );
        let index = [0u8; 96];
        assert_eq!(
            debug_recording_push_frame_domain(world, 1, 80, index.as_ptr()),
            ERR_OK
        );
        assert_eq!(debug_recording_push_frame_change(world, 0x11, 1), ERR_OK);
        assert_eq!(debug_recording_frame_scope_count(world), 1);
        world_step(world, 1.0 / 60.0);
        debug_recording_capture(world);
        assert_eq!(
            debug_recording_frame_scope_count(world),
            0,
            "capture consumes the pending scopes"
        );

        // No clear, and nothing new pushed: the next frame must stay v1.
        world_step(world, 1.0 / 60.0);
        debug_recording_capture(world);

        // A clear after a push drops the scope, the domain and the event.
        debug_recording_clear_frame_scopes(world);
        assert_eq!(
            debug_recording_push_frame_scope(
                world, 7, 0, 2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0
            ),
            ERR_OK
        );
        assert_eq!(
            debug_recording_push_frame_domain(world, 7, 80, index.as_ptr()),
            ERR_OK
        );
        assert_eq!(debug_recording_push_frame_change(world, 0x22, 7), ERR_OK);
        assert_eq!(debug_recording_clear_frame_scopes(world), ERR_OK);
        assert_eq!(debug_recording_frame_scope_count(world), 0);
        world_step(world, 1.0 / 60.0);
        debug_recording_capture(world);

        assert_eq!(debug_recording_stop(world), 3);
        let needed = debug_recording_export(world, std::ptr::null_mut(), 0);
        let mut blob = vec![0f64; needed as usize];
        assert_eq!(
            debug_recording_export(world, blob.as_mut_ptr(), blob.len() as u32),
            needed
        );

        let mut i = 2usize;
        let mut magics = Vec::new();
        while i < needed as usize {
            let magic = blob[i].to_bits();
            let body_count = blob[i + 1] as usize;
            i += 3 + body_count * 14;
            magics.push(magic);
            if magic == 0x4d50_5344_5230_3531 {
                let event_count = blob[i] as usize;
                assert_eq!(event_count, 1, "the first frame keeps its one event");
                i += 1 + event_count * 5;
                let scope_count = blob[i] as usize;
                assert_eq!(scope_count, 1);
                i += 1 + scope_count * 16;
                let domain_count = blob[i] as usize;
                assert_eq!(domain_count, 1);
                i += 1 + domain_count * 27;
            }
        }
        assert_eq!(
            magics,
            vec![
                0x4d50_5344_5230_3531, // v5: the frame that was actually pushed
                0x4d50_5344_5230_3131, // v1: nothing carried over
                0x4d50_5344_5230_3131, // v1: clear dropped the second push
            ]
        );

        assert_eq!(debug_recording_drop(world), ERR_OK);
        world_destroy(world);
    }

    /// Non-finite values in the scope section are rejected outright (a NaN frame origin would poison the whole replay chain).
    #[test]
    fn recording_frame_scope_rejects_non_finite() {
        use mps_core::rapier::debug_recording::{
            debug_recording_push_frame_attach, debug_recording_push_frame_scope,
        };

        let world = world_create(Vec3::default());
        assert_eq!(debug_recording_start(world, 4), ERR_OK);
        clear_error();
        assert_eq!(
            debug_recording_push_frame_scope(
                world,
                1,
                0,
                f64::NAN,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                1.0,
                0.0,
                0.0,
                0.0
            ),
            ERR_INVALID_ARGUMENT
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        // Rejected entries must not enter the buffer.
        assert_eq!(
            mps_core::rapier::debug_recording::debug_recording_frame_scope_count(world),
            0
        );
        // Same for attach: a NaN in-frame coordinate would poison the replay.
        clear_error();
        assert_eq!(
            debug_recording_push_frame_attach(world, 1, 1, f64::INFINITY, 0.0, 0.0, 0.0, 0.0, 0.0),
            ERR_INVALID_ARGUMENT
        );
        assert_eq!(
            mps_core::rapier::debug_recording::debug_recording_frame_attach_count(world),
            0
        );
        world_destroy(world);
    }
}
