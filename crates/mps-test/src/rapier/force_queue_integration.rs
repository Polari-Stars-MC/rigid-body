//! Integration tests for the shared-memory force queue (Task 7: end-to-end)
//!
//! Tests the full cycle: Java enqueues N forces → native consumes → Rapier bodies have correct forces.
//! This test simulates the Java side in Rust to verify the FFI contract.

#[test]
fn force_queue_integration_full_cycle() {
    use mps_core::rapier::error::{ERR_INVALID_ARGUMENT, ERR_NULL_POINTER, ERR_OK};
    use mps_core::rapier::ffi::Vec3;
    use mps_core::rapier::ffi::force_queue::{ForceQueueHeader, rigid_body_consume_force_queue};
    use mps_core::rapier::ffi::types::BodyStatus;
    use mps_core::rapier::rigid_body::{
        rigid_body_builder_build, rigid_body_builder_create, world_insert_rigid_body,
    };
    use mps_core::rapier::world::{world_create, world_destroy};
    use std::alloc::{Layout, alloc};
    use std::ptr;
    use std::sync::atomic::Ordering;

    // 1. Create a physics world
    let gravity = Vec3 {
        x: 0.0,
        y: -9.81,
        z: 0.0,
    };
    let world = world_create(gravity);
    assert!(!world.is_null());

    // 2. Create dynamic bodies using builder pattern
    let builder1 = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    let builder2 = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    assert!(!builder1.is_null());
    assert!(!builder2.is_null());

    let body1_ptr = rigid_body_builder_build(builder1);
    let body2_ptr = rigid_body_builder_build(builder2);
    assert!(!body1_ptr.is_null());
    assert!(!body2_ptr.is_null());

    let body1_handle = world_insert_rigid_body(world, body1_ptr);
    let body2_handle = world_insert_rigid_body(world, body2_ptr);
    assert_ne!(body1_handle, 0);
    assert_ne!(body2_handle, 0);

    // 3. Allocate a force queue (capacity=16, stride=7 for force+torque)
    let capacity = 16u64;
    let stride = 7u32;
    let bitmap_words = capacity.div_ceil(64);
    let header_size = 64usize;
    let bitmap_size = bitmap_words as usize * 8;
    let payload_size = capacity as usize * stride as usize * 8;
    let total_size = header_size + bitmap_size + payload_size;

    let layout = Layout::from_size_align(total_size, 64).unwrap();
    let ptr = unsafe { alloc(layout) };
    assert!(!ptr.is_null());

    // 4. Initialize header
    let hdr = ptr as *mut ForceQueueHeader;
    unsafe {
        (*hdr).capacity = capacity;
        (*hdr).head = 0;
        (*hdr).tail = 0;
        (*hdr).generation = 0;
        (*hdr).stride = stride;
        (*hdr).flags = 0;
    }

    // 5. Zero bitmap and payload
    unsafe {
        ptr::write_bytes(ptr.add(header_size), 0, bitmap_size + payload_size);
    }

    // 6. Verify header validation
    unsafe {
        assert_eq!((*hdr).validate(), ERR_OK);
    }

    // 7. Enqueue a force on body1 (slot 0)
    unsafe {
        let payload = (*hdr).payload_mut();
        let base = 0;
        payload[base] = body1_handle as f64;
        payload[base + 1] = 100.0; // fx
        payload[base + 2] = 0.0; // fy
        payload[base + 3] = 0.0; // fz
        payload[base + 4] = 0.0; // tx
        payload[base + 5] = 0.0; // ty
        payload[base + 6] = 0.0; // tz
    }
    // Set bitmap bit 0
    unsafe {
        let bitmap = (*hdr).bitmap();
        bitmap[0].store(1u64, Ordering::Release);
    }
    // Advance head
    unsafe {
        let head_ptr = core::ptr::addr_of_mut!((*hdr).head) as *mut std::sync::atomic::AtomicU64;
        (*head_ptr).store(1, Ordering::Release);
    }

    // 8. Enqueue a force on body2 (slot 1)
    unsafe {
        let payload = (*hdr).payload_mut();
        let base = stride as usize;
        payload[base] = body2_handle as f64;
        payload[base + 1] = 0.0; // fx
        payload[base + 2] = 50.0; // fy
        payload[base + 3] = 0.0; // fz
        payload[base + 4] = 0.0; // tx
        payload[base + 5] = 10.0; // ty (torque)
        payload[base + 6] = 0.0; // tz
    }
    // Set bitmap bit 1
    unsafe {
        let bitmap = (*hdr).bitmap();
        bitmap[0].store(
            bitmap[0].load(Ordering::Acquire) | (1u64 << 1),
            Ordering::Release,
        );
    }
    // Advance head
    unsafe {
        let head_ptr = core::ptr::addr_of_mut!((*hdr).head) as *mut std::sync::atomic::AtomicU64;
        (*head_ptr).store(2, Ordering::Release);
    }

    // 9. Call the consumer
    let ret = rigid_body_consume_force_queue(world, hdr);
    assert_eq!(ret, ERR_OK);

    // 10. Verify tail advanced to 2
    unsafe {
        let tail_ptr = core::ptr::addr_of!((*hdr).tail) as *const std::sync::atomic::AtomicU64;
        assert_eq!((*tail_ptr).load(Ordering::Acquire), 2);
    }

    // 11. Verify bitmap bits cleared
    unsafe {
        let bitmap = (*hdr).bitmap();
        assert_eq!(bitmap[0].load(Ordering::Acquire), 0);
    }

    // 12. Test paused flag - should skip processing
    unsafe {
        (*hdr).flags = 1; // set paused
        (*hdr).head = 3;
        // Add another force
        let payload = (*hdr).payload_mut();
        let base = 2 * stride as usize;
        payload[base] = body1_handle as f64;
        payload[base + 1] = 100.0;
        payload[base + 2] = 0.0;
        payload[base + 3] = 0.0;
        payload[base + 4] = 0.0;
        payload[base + 5] = 0.0;
        payload[base + 6] = 0.0;
        let bitmap = (*hdr).bitmap();
        bitmap[0].store(
            bitmap[0].load(Ordering::Acquire) | (1u64 << 2),
            Ordering::Release,
        );
    }
    let ret = rigid_body_consume_force_queue(world, hdr);
    assert_eq!(ret, ERR_OK);
    // Tail should NOT have advanced (still 2) because paused
    unsafe {
        let tail_ptr = core::ptr::addr_of!((*hdr).tail) as *const std::sync::atomic::AtomicU64;
        assert_eq!((*tail_ptr).load(Ordering::Acquire), 2);
    }

    // 13. Clear paused and process again
    unsafe {
        (*hdr).flags = 0;
    }
    let ret = rigid_body_consume_force_queue(world, hdr);
    assert_eq!(ret, ERR_OK);
    unsafe {
        let tail_ptr = core::ptr::addr_of!((*hdr).tail) as *const std::sync::atomic::AtomicU64;
        assert_eq!((*tail_ptr).load(Ordering::Acquire), 3);
    }

    // 14. Test null pointer error
    let ret = rigid_body_consume_force_queue(ptr::null_mut(), hdr);
    assert_eq!(ret, ERR_NULL_POINTER);
    let ret = rigid_body_consume_force_queue(world, ptr::null_mut());
    assert_eq!(ret, ERR_NULL_POINTER);

    // 15. Test invalid stride
    unsafe {
        (*hdr).stride = 5;
    }
    let ret = rigid_body_consume_force_queue(world, hdr);
    assert_eq!(ret, ERR_INVALID_ARGUMENT);

    // 16. Test non-power-of-2 capacity
    unsafe {
        (*hdr).stride = 7;
        (*hdr).capacity = 1000;
    }
    let ret = rigid_body_consume_force_queue(world, hdr);
    assert_eq!(ret, ERR_INVALID_ARGUMENT);

    // 17. Non-finite payloads are consumed and rejected before entering Rapier.
    unsafe {
        (*hdr).capacity = capacity;
        (*hdr).stride = stride;
        let payload = (*hdr).payload_mut();
        let base = 3 * stride as usize;
        payload[base] = body1_handle as f64;
        payload[base + 1] = f64::NAN;
        payload[base + 2] = 0.0;
        payload[base + 3] = 0.0;
        payload[base + 4] = 0.0;
        payload[base + 5] = 0.0;
        payload[base + 6] = 0.0;
        let bitmap = (*hdr).bitmap();
        bitmap[0].store(1u64 << 3, Ordering::Release);
        let head_ptr = core::ptr::addr_of_mut!((*hdr).head) as *mut std::sync::atomic::AtomicU64;
        (*head_ptr).store(4, Ordering::Release);
    }
    let ret = rigid_body_consume_force_queue(world, hdr);
    assert_eq!(ret, ERR_INVALID_ARGUMENT);
    unsafe {
        let tail_ptr = core::ptr::addr_of!((*hdr).tail) as *const std::sync::atomic::AtomicU64;
        assert_eq!((*tail_ptr).load(Ordering::Acquire), 4);
        let bitmap = (*hdr).bitmap();
        assert_eq!(bitmap[0].load(Ordering::Acquire), 0);
    }
    // The rejected slot is not retried and cannot block the next consume call.
    let ret = rigid_body_consume_force_queue(world, hdr);
    assert_eq!(ret, ERR_OK);
    unsafe {
        let tail_ptr = core::ptr::addr_of!((*hdr).tail) as *const std::sync::atomic::AtomicU64;
        assert_eq!((*tail_ptr).load(Ordering::Acquire), 4);
    }

    // 18. Cleanup
    unsafe {
        world_destroy(world);
        std::alloc::dealloc(ptr, layout);
    }
}

#[test]
fn force_queue_integration_stride6_only_force() {
    use mps_core::rapier::error::ERR_OK;
    use mps_core::rapier::ffi::Vec3;
    use mps_core::rapier::ffi::force_queue::{ForceQueueHeader, rigid_body_consume_force_queue};
    use mps_core::rapier::ffi::types::BodyStatus;
    use mps_core::rapier::rigid_body::{
        rigid_body_builder_build, rigid_body_builder_create, world_insert_rigid_body,
    };
    use mps_core::rapier::world::{world_create, world_destroy};
    use std::alloc::{Layout, alloc};
    use std::ptr;
    use std::sync::atomic::Ordering;

    // Test with stride=6 (force only, no torque)
    let gravity = Vec3 {
        x: 0.0,
        y: -9.81,
        z: 0.0,
    };
    let world = world_create(gravity);
    assert!(!world.is_null());

    let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    let body_ptr = rigid_body_builder_build(builder);
    let body_handle = world_insert_rigid_body(world, body_ptr);
    assert_ne!(body_handle, 0);

    let capacity = 8u64;
    let stride = 6u32;
    let bitmap_words = capacity.div_ceil(64);
    let header_size = 64usize;
    let bitmap_size = bitmap_words as usize * 8;
    let payload_size = capacity as usize * stride as usize * 8;
    let total_size = header_size + bitmap_size + payload_size;

    let layout = Layout::from_size_align(total_size, 64).unwrap();
    let ptr = unsafe { alloc(layout) };
    assert!(!ptr.is_null());

    let hdr = ptr as *mut ForceQueueHeader;
    unsafe {
        (*hdr).capacity = capacity;
        (*hdr).head = 0;
        (*hdr).tail = 0;
        (*hdr).generation = 0;
        (*hdr).stride = stride;
        (*hdr).flags = 0;
    }
    unsafe {
        ptr::write_bytes(ptr.add(header_size), 0, bitmap_size + payload_size);
    }

    // Enqueue force only (stride=6)
    unsafe {
        let payload = (*hdr).payload_mut();
        // slot 0: base = 0
        payload[0] = body_handle as f64;
        payload[1] = 10.0; // fx
        payload[2] = 20.0; // fy
        payload[3] = 30.0; // fz
    }
    {
        let bitmap = unsafe { (*hdr).bitmap() };
        bitmap[0].store(1u64, Ordering::Release);
    }
    unsafe {
        let head_ptr = core::ptr::addr_of_mut!((*hdr).head) as *mut std::sync::atomic::AtomicU64;
        (*head_ptr).store(1, Ordering::Release);
    }

    let ret = rigid_body_consume_force_queue(world, hdr);
    assert_eq!(ret, ERR_OK);

    unsafe {
        let tail_ptr = core::ptr::addr_of!((*hdr).tail) as *const std::sync::atomic::AtomicU64;
        assert_eq!((*tail_ptr).load(Ordering::Acquire), 1);
    }

    // Cleanup
    unsafe {
        world_destroy(world);
        std::alloc::dealloc(ptr, layout);
    }
}

#[test]
fn force_queue_integration_cancel_by_index() {
    use mps_core::rapier::error::ERR_OK;
    use mps_core::rapier::ffi::Vec3;
    use mps_core::rapier::ffi::force_queue::{ForceQueueHeader, rigid_body_consume_force_queue};
    use mps_core::rapier::ffi::types::BodyStatus;
    use mps_core::rapier::rigid_body::{
        rigid_body_builder_build, rigid_body_builder_create, world_insert_rigid_body,
    };
    use mps_core::rapier::world::{world_create, world_destroy};
    use std::alloc::{Layout, alloc};
    use std::ptr;
    use std::sync::atomic::Ordering;

    // Test O(1) cancellation by clearing bitmap bit
    let gravity = Vec3 {
        x: 0.0,
        y: -9.81,
        z: 0.0,
    };
    let world = world_create(gravity);
    assert!(!world.is_null());

    let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    let body_ptr = rigid_body_builder_build(builder);
    let body_handle = world_insert_rigid_body(world, body_ptr);
    assert_ne!(body_handle, 0);

    let capacity = 8u64;
    let stride = 7u32;
    let bitmap_words = capacity.div_ceil(64);
    let header_size = 64usize;
    let bitmap_size = bitmap_words as usize * 8;
    let payload_size = capacity as usize * stride as usize * 8;
    let total_size = header_size + bitmap_size + payload_size;

    let layout = Layout::from_size_align(total_size, 64).unwrap();
    let ptr = unsafe { alloc(layout) };
    assert!(!ptr.is_null());

    let hdr = ptr as *mut ForceQueueHeader;
    unsafe {
        (*hdr).capacity = capacity;
        (*hdr).head = 0;
        (*hdr).tail = 0;
        (*hdr).generation = 0;
        (*hdr).stride = stride;
        (*hdr).flags = 0;
    }
    unsafe {
        ptr::write_bytes(ptr.add(header_size), 0, bitmap_size + payload_size);
    }

    // Enqueue 3 forces
    for i in 0..3u64 {
        unsafe {
            let payload = (*hdr).payload_mut();
            let base = i as usize * stride as usize;
            payload[base] = body_handle as f64;
            payload[base + 1] = 10.0 * (i + 1) as f64;
            payload[base + 2] = 0.0;
            payload[base + 3] = 0.0;
            payload[base + 4] = 0.0;
            payload[base + 5] = 0.0;
            payload[base + 6] = 0.0;
            let bitmap = (*hdr).bitmap();
            bitmap[0].store(
                bitmap[0].load(Ordering::Acquire) | (1u64 << i),
                Ordering::Release,
            );
            let head_ptr =
                core::ptr::addr_of_mut!((*hdr).head) as *mut std::sync::atomic::AtomicU64;
            (*head_ptr).store(i + 1, Ordering::Release);
        }
    }

    // Cancel the middle one (index 1)
    unsafe {
        let bitmap = (*hdr).bitmap();
        let current = bitmap[0].load(Ordering::Acquire);
        bitmap[0].store(current & !(1u64 << 1), Ordering::Release);
    }

    // Consume - should only process indices 0 and 2
    let ret = rigid_body_consume_force_queue(world, hdr);
    assert_eq!(ret, ERR_OK);

    // Tail should advance to 3 (all slots processed/skipped)
    unsafe {
        let tail_ptr = core::ptr::addr_of!((*hdr).tail) as *const std::sync::atomic::AtomicU64;
        assert_eq!((*tail_ptr).load(Ordering::Acquire), 3);
    }

    // Bitmap should be cleared
    unsafe {
        let bitmap = (*hdr).bitmap();
        assert_eq!(bitmap[0].load(Ordering::Acquire), 0);
    }

    // Cleanup
    unsafe {
        world_destroy(world);
        std::alloc::dealloc(ptr, layout);
    }
}

#[test]
fn force_queue_integration_wrap_around() {
    use mps_core::rapier::error::ERR_OK;
    use mps_core::rapier::ffi::Vec3;
    use mps_core::rapier::ffi::force_queue::{ForceQueueHeader, rigid_body_consume_force_queue};
    use mps_core::rapier::ffi::types::BodyStatus;
    use mps_core::rapier::rigid_body::{
        rigid_body_builder_build, rigid_body_builder_create, world_insert_rigid_body,
    };
    use mps_core::rapier::world::{world_create, world_destroy};
    use std::alloc::{Layout, alloc};
    use std::ptr;
    use std::sync::atomic::Ordering;

    // Test generation counter increment on head wrap
    let gravity = Vec3 {
        x: 0.0,
        y: -9.81,
        z: 0.0,
    };
    let world = world_create(gravity);
    assert!(!world.is_null());

    let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    let body_ptr = rigid_body_builder_build(builder);
    let body_handle = world_insert_rigid_body(world, body_ptr);
    assert_ne!(body_handle, 0);

    let capacity = 4u64; // Small capacity to force wrap
    let stride = 7u32;
    let bitmap_words = capacity.div_ceil(64);
    let header_size = 64usize;
    let bitmap_size = bitmap_words as usize * 8;
    let payload_size = capacity as usize * stride as usize * 8;
    let total_size = header_size + bitmap_size + payload_size;

    let layout = Layout::from_size_align(total_size, 64).unwrap();
    let ptr = unsafe { alloc(layout) };
    assert!(!ptr.is_null());

    let hdr = ptr as *mut ForceQueueHeader;
    unsafe {
        (*hdr).capacity = capacity;
        (*hdr).head = 0;
        (*hdr).tail = 0;
        (*hdr).generation = 0;
        (*hdr).stride = stride;
        (*hdr).flags = 0;
    }
    unsafe {
        ptr::write_bytes(ptr.add(header_size), 0, bitmap_size + payload_size);
    }

    // Fill the queue (capacity=4, so the ring index wraps every four slots).
    for wrap in 0..2 {
        for i in 0..capacity {
            unsafe {
                let payload = (*hdr).payload_mut();
                let base = i as usize * stride as usize;
                payload[base] = body_handle as f64;
                payload[base + 1] = 1.0;
                payload[base + 2] = 0.0;
                payload[base + 3] = 0.0;
                payload[base + 4] = 0.0;
                payload[base + 5] = 0.0;
                payload[base + 6] = 0.0;
                let bitmap = (*hdr).bitmap();
                bitmap[0].store(
                    bitmap[0].load(Ordering::Acquire) | (1u64 << i),
                    Ordering::Release,
                );
                let head_ptr =
                    core::ptr::addr_of_mut!((*hdr).head) as *mut std::sync::atomic::AtomicU64;
                (*head_ptr).store(wrap * capacity + i + 1, Ordering::Release);
            }
        }
        // Consume
        let ret = rigid_body_consume_force_queue(world, hdr);
        assert_eq!(ret, ERR_OK);
        // After first wrap, generation should increment (producer responsibility)
        if wrap == 0 {
            unsafe {
                // Simulate Java producer incrementing generation on head wrap
                let gen_ptr =
                    core::ptr::addr_of_mut!((*hdr).generation) as *mut std::sync::atomic::AtomicU64;
                (*gen_ptr).store(1, Ordering::Release);
            }
        }
        // Clear bitmap for next iteration
        unsafe {
            let bitmap = (*hdr).bitmap();
            bitmap[0].store(0, Ordering::Release);
        }
    }

    // Cleanup
    unsafe {
        world_destroy(world);
        std::alloc::dealloc(ptr, layout);
    }
}

mod java_side {
    use mps_core::rapier::error::ERR_OK;
    use mps_core::rapier::ffi::Vec3;
    use mps_core::rapier::ffi::force_queue::{ForceQueueHeader, rigid_body_consume_force_queue};
    use mps_core::rapier::ffi::types::BodyStatus;
    use mps_core::rapier::rigid_body::{
        rigid_body_builder_build, rigid_body_builder_create, rigid_body_get_force,
        world_insert_rigid_body,
    };
    use mps_core::rapier::world::world_create;
    use std::sync::atomic::Ordering;

    /// One recorded Java producer action. Replaying the same log twice is the
    /// Java-side contract: the consumer is a pure function of the published slots.
    pub(super) enum JavaReplayOp {
        /// Publish one slot. `force` is `(fx, fy, fz)`; `torque` is `(tx, ty, tz)`
        /// and is ignored when the queue stride is 6.
        Enqueue {
            force: (f64, f64, f64),
            torque: (f64, f64, f64),
        },
        /// O(1) cancel: clear the bitmap bit. The slot stays in the head/tail range
        /// and the consumer must skip it.
        Cancel { index: u64 },
        /// Set or clear flags bit 0. A paused consume must not move `tail`.
        SetPaused { paused: bool },
        /// One consumer call, exactly what the JVM does once per frame.
        Consume,
    }

    pub(super) struct QueueMemory {
        ptr: *mut u8,
        layout: std::alloc::Layout,
        pub(super) hdr: *mut ForceQueueHeader,
    }

    impl Drop for QueueMemory {
        fn drop(&mut self) {
            unsafe { std::alloc::dealloc(self.ptr, self.layout) }
        }
    }

    pub(super) fn alloc_queue(capacity: u64, stride: u32) -> QueueMemory {
        let bitmap_words = capacity.div_ceil(64);
        let header_size = 64usize;
        let bitmap_size = bitmap_words as usize * 8;
        let payload_size = capacity as usize * stride as usize * 8;
        let total_size = header_size + bitmap_size + payload_size;
        let layout = std::alloc::Layout::from_size_align(total_size, 64).unwrap();
        let ptr = unsafe { std::alloc::alloc(layout) };
        assert!(!ptr.is_null());
        let hdr = ptr as *mut ForceQueueHeader;
        unsafe {
            (*hdr).capacity = capacity;
            (*hdr).head = 0;
            (*hdr).tail = 0;
            (*hdr).generation = 0;
            (*hdr).stride = stride;
            (*hdr).flags = 0;
            std::ptr::write_bytes(ptr.add(header_size), 0, bitmap_size + payload_size);
        }
        QueueMemory { ptr, layout, hdr }
    }

    pub(super) fn store_u64(field: *mut u64, value: u64) {
        unsafe {
            (*(field as *mut std::sync::atomic::AtomicU64)).store(value, Ordering::Release);
        }
    }

    pub(super) fn load_u64(field: *const u64) -> u64 {
        unsafe { (*(field as *const std::sync::atomic::AtomicU64)).load(Ordering::Acquire) }
    }

    /// Java is the sole writer of a slot: payload, then the bitmap bit, then `head`.
    pub(super) fn java_enqueue(
        hdr: *mut ForceQueueHeader,
        body_handle: u64,
        force: (f64, f64, f64),
        torque: (f64, f64, f64),
    ) {
        unsafe {
            let stride = (*hdr).stride as u64;
            let capacity = (*hdr).capacity;
            let head = load_u64(core::ptr::addr_of!((*hdr).head));
            let index = head & (capacity - 1);
            let payload = (*hdr).payload_mut();
            let base = index as usize * stride as usize;
            payload[base] = body_handle as f64;
            payload[base + 1] = force.0;
            payload[base + 2] = force.1;
            payload[base + 3] = force.2;
            if stride == 7 {
                payload[base + 4] = torque.0;
                payload[base + 5] = torque.1;
                payload[base + 6] = torque.2;
            }
            let bitmap = (*hdr).bitmap();
            let word = (index / 64) as usize;
            let bit = index % 64;
            bitmap[word].fetch_or(1u64 << bit, Ordering::Release);
            let next = head.wrapping_add(1);
            // ABA token: the producer bumps `generation` when the ring wraps, i.e.
            // when the next publish lands back on slot 0. `wrapping_add` is what
            // carries the counter itself past `u64::MAX`.
            if next & (capacity - 1) == 0 {
                store_u64(
                    core::ptr::addr_of_mut!((*hdr).generation),
                    load_u64(core::ptr::addr_of!((*hdr).generation)).wrapping_add(1),
                );
            }
            store_u64(core::ptr::addr_of_mut!((*hdr).head), next);
        }
    }

    fn java_cancel(hdr: *mut ForceQueueHeader, index: u64) {
        unsafe {
            let bitmap = (*hdr).bitmap();
            let word = (index / 64) as usize;
            let bit = index % 64;
            bitmap[word].fetch_and(!(1u64 << bit), Ordering::Release);
        }
    }

    fn java_set_paused(hdr: *mut ForceQueueHeader, paused: bool) {
        unsafe {
            let flags = core::ptr::addr_of_mut!((*hdr).flags) as *mut std::sync::atomic::AtomicU32;
            (*flags).store(u32::from(paused), Ordering::Release);
        }
    }

    pub(super) fn replay(
        world: *mut mps_core::rapier::ffi::types::WorldHandle,
        hdr: *mut ForceQueueHeader,
        body_handle: u64,
        ops: &[JavaReplayOp],
    ) {
        for op in ops {
            match *op {
                JavaReplayOp::Enqueue { force, torque } => {
                    java_enqueue(hdr, body_handle, force, torque)
                }
                JavaReplayOp::Cancel { index } => java_cancel(hdr, index),
                JavaReplayOp::SetPaused { paused } => java_set_paused(hdr, paused),
                JavaReplayOp::Consume => {
                    let ret = rigid_body_consume_force_queue(world, hdr);
                    assert_eq!(ret, ERR_OK);
                }
            }
        }
    }

    pub(super) fn spawn_dynamic_body() -> (*mut mps_core::rapier::ffi::types::WorldHandle, u64) {
        use mps_core::rapier::rigid_body::rigid_body_builder_set_additional_mass_properties;

        let world = world_create(Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        });
        assert!(!world.is_null());
        let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        // A mass with no inertia is a point mass: `add_torque` stores the torque,
        // but the solver divides by a zero principal inertia and the angular
        // velocity stays zero. The unit inertia makes the torque observable.
        rigid_body_builder_set_additional_mass_properties(
            builder,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            1.0,
            Vec3 {
                x: 1.0,
                y: 1.0,
                z: 1.0,
            },
        );
        let body = rigid_body_builder_build(builder);
        let handle = world_insert_rigid_body(world, body);
        assert_ne!(handle, 0);
        (world, handle)
    }

    pub(super) fn user_force_of(
        world: *mut mps_core::rapier::ffi::types::WorldHandle,
        handle: u64,
    ) -> (f64, f64, f64) {
        let force = rigid_body_get_force(world, handle);
        (force.x, force.y, force.z)
    }

    /// The Java-side log, written once and replayed on a fresh world. The cancelled
    /// slot (index 1, +1000 N) must not contribute; the paused frame must not
    /// publish its slot until the flag is cleared.
    pub(super) fn java_side_script() -> Vec<JavaReplayOp> {
        vec![
            JavaReplayOp::Enqueue {
                force: (10.0, 0.0, 0.0),
                torque: (0.0, 0.0, 0.0),
            },
            JavaReplayOp::Enqueue {
                force: (1000.0, 0.0, 0.0),
                torque: (0.0, 0.0, 0.0),
            },
            JavaReplayOp::Enqueue {
                force: (3.0, -4.0, 5.0),
                torque: (0.0, 0.0, 0.0),
            },
            JavaReplayOp::Cancel { index: 1 },
            JavaReplayOp::Consume,
            JavaReplayOp::Enqueue {
                force: (7.0, 0.0, 0.0),
                torque: (0.0, 0.0, 0.0),
            },
            JavaReplayOp::SetPaused { paused: true },
            JavaReplayOp::Consume,
            JavaReplayOp::SetPaused { paused: false },
            JavaReplayOp::Consume,
        ]
    }

    /// Deterministic stand-in for a property test. `mps-test` does not depend on
    /// `proptest`, and a dev-dependency would not be visible to this integration
    /// test (the harness compiles `mps-test` as a normal crate). A fixed-seed
    /// xorshift stream keeps the property: every script replays to the same force.
    fn xorshift64(state: &mut u64) -> u64 {
        let mut x = *state;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        *state = x;
        x
    }

    pub(super) fn script_from_seed(seed: u64, steps: usize) -> Vec<JavaReplayOp> {
        let mut state = seed | 1;
        let mut ops = Vec::with_capacity(steps * 2);
        for next_index in 0..steps {
            let next_index = next_index as u64;
            let roll = xorshift64(&mut state);
            let magnitude = (roll % 17) as f64;
            ops.push(JavaReplayOp::Enqueue {
                force: (magnitude, 0.0, 0.0),
                torque: (0.0, 0.0, 0.0),
            });
            // Cancel about one slot in four. The cancelled magnitude must not be
            // part of the expected sum, which is recomputed from the same script.
            if roll.is_multiple_of(4) {
                ops.push(JavaReplayOp::Cancel { index: next_index });
            }
            if roll.is_multiple_of(5) {
                ops.push(JavaReplayOp::SetPaused { paused: true });
                ops.push(JavaReplayOp::Consume);
                ops.push(JavaReplayOp::SetPaused { paused: false });
            }
            ops.push(JavaReplayOp::Consume);
        }
        ops
    }

    pub(super) fn expected_force(ops: &[JavaReplayOp]) -> f64 {
        // Keyed by the ring index the producer published, not by position in the
        // pending batch. A consume drains whatever is still pending; a cancel
        // clears exactly the slot whose ring index it names.
        let mut pending: Vec<(u64, f64)> = Vec::new();
        let mut total = 0.0;
        let mut paused = false;
        let mut published = 0u64;
        for op in ops {
            match *op {
                JavaReplayOp::Enqueue { force, .. } => {
                    pending.push((published & 15, force.0));
                    published += 1;
                }
                JavaReplayOp::Cancel { index } => {
                    let ring = index & 15;
                    pending.retain(|(slot, _)| *slot != ring);
                }
                JavaReplayOp::SetPaused { paused: flag } => paused = flag,
                JavaReplayOp::Consume => {
                    if paused {
                        continue;
                    }
                    for (_, value) in pending.drain(..) {
                        total += value;
                    }
                }
            }
        }
        total
    }
}

#[test]
fn force_queue_non_finite_slot_is_consumed_and_following_slot_is_applied() {
    use java_side::{alloc_queue, java_enqueue, load_u64, spawn_dynamic_body, user_force_of};
    use mps_core::rapier::error::{ERR_INVALID_ARGUMENT, ERR_OK, last_error_code};
    use mps_core::rapier::ffi::force_queue::rigid_body_consume_force_queue;
    use mps_core::rapier::world::world_destroy;
    use std::sync::atomic::Ordering;

    let (world, handle) = spawn_dynamic_body();
    let queue = alloc_queue(8, 7);
    java_enqueue(queue.hdr, handle, (10.0, 0.0, 0.0), (0.0, 0.0, 0.0));
    java_enqueue(
        queue.hdr,
        handle,
        (f64::NAN, 1000.0, 1000.0),
        (1000.0, 1000.0, 1000.0),
    );
    java_enqueue(queue.hdr, handle, (3.0, -4.0, 5.0), (0.0, 0.0, 0.0));

    assert_eq!(
        rigid_body_consume_force_queue(world, queue.hdr),
        ERR_INVALID_ARGUMENT
    );
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
    assert_eq!(user_force_of(world, handle), (13.0, -4.0, 5.0));
    unsafe {
        assert_eq!(load_u64(core::ptr::addr_of!((*queue.hdr).head)), 3);
        assert_eq!(load_u64(core::ptr::addr_of!((*queue.hdr).tail)), 3);
        assert_eq!((*queue.hdr).bitmap()[0].load(Ordering::Acquire), 0);
    }

    // A retry finds an empty queue and does not apply A or C a second time.
    assert_eq!(rigid_body_consume_force_queue(world, queue.hdr), ERR_OK);
    assert_eq!(user_force_of(world, handle), (13.0, -4.0, 5.0));
    world_destroy(world);
}

#[test]
fn force_queue_non_finite_rejection_continues_across_ring_wrap() {
    use java_side::{alloc_queue, java_enqueue, load_u64, spawn_dynamic_body, user_force_of};
    use mps_core::rapier::error::{ERR_INVALID_ARGUMENT, ERR_OK};
    use mps_core::rapier::ffi::Bool;
    use mps_core::rapier::ffi::force_queue::rigid_body_consume_force_queue;
    use mps_core::rapier::rigid_body::rigid_body_reset_force;
    use mps_core::rapier::world::world_destroy;
    use std::sync::atomic::Ordering;

    let (world, handle) = spawn_dynamic_body();
    let queue = alloc_queue(4, 7);
    // Drain three warm-up slots so A occupies slot 3, NaN B wraps to slot 0,
    // and C occupies slot 1 in the next batch.
    for _ in 0..3 {
        java_enqueue(queue.hdr, handle, (1.0, 0.0, 0.0), (0.0, 0.0, 0.0));
    }
    assert_eq!(rigid_body_consume_force_queue(world, queue.hdr), ERR_OK);
    assert_eq!(
        rigid_body_reset_force(world, handle, Bool::FALSE),
        Bool::TRUE
    );

    java_enqueue(queue.hdr, handle, (10.0, 0.0, 0.0), (0.0, 0.0, 0.0));
    java_enqueue(queue.hdr, handle, (f64::NAN, 0.0, 0.0), (0.0, 0.0, 0.0));
    java_enqueue(queue.hdr, handle, (5.0, 0.0, 0.0), (0.0, 0.0, 0.0));

    assert_eq!(
        rigid_body_consume_force_queue(world, queue.hdr),
        ERR_INVALID_ARGUMENT
    );
    assert_eq!(user_force_of(world, handle), (15.0, 0.0, 0.0));
    unsafe {
        assert_eq!(load_u64(core::ptr::addr_of!((*queue.hdr).head)), 6);
        assert_eq!(load_u64(core::ptr::addr_of!((*queue.hdr).tail)), 6);
        assert_eq!((*queue.hdr).bitmap()[0].load(Ordering::Acquire), 0);
    }

    assert_eq!(rigid_body_consume_force_queue(world, queue.hdr), ERR_OK);
    assert_eq!(user_force_of(world, handle), (15.0, 0.0, 0.0));
    world_destroy(world);
}

#[test]
fn force_queue_java_side_replay_is_deterministic() {
    use java_side::{
        alloc_queue, java_side_script, load_u64, replay, spawn_dynamic_body, user_force_of,
    };
    use mps_core::rapier::world::world_destroy;

    let script = java_side_script();
    let mut seen = Vec::new();
    for _ in 0..2 {
        let (world, handle) = spawn_dynamic_body();
        let queue = alloc_queue(8, 7);
        replay(world, queue.hdr, handle, &script);
        // 10 + 3 + 7; the cancelled +1000 never reaches the body, and the
        // paused consume does not drop the last slot.
        assert_eq!(user_force_of(world, handle), (20.0, -4.0, 5.0));
        unsafe {
            assert_eq!(load_u64(core::ptr::addr_of!((*queue.hdr).tail)), 4);
            assert_eq!(load_u64(core::ptr::addr_of!((*queue.hdr).head)), 4);
        }
        seen.push(user_force_of(world, handle));
        world_destroy(world);
    }
    assert_eq!(seen[0], seen[1]);
}

#[test]
fn force_queue_multithreaded_producer_consumer() {
    use java_side::{alloc_queue, java_enqueue, load_u64, spawn_dynamic_body, user_force_of};
    use mps_core::rapier::error::ERR_OK;
    use mps_core::rapier::ffi::force_queue::rigid_body_consume_force_queue;
    use mps_core::rapier::world::world_destroy;
    use std::sync::Arc;
    use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
    use std::thread;

    let (world, handle) = spawn_dynamic_body();
    let capacity = 8u64;
    let queue = alloc_queue(capacity, 7);
    // Raw pointers are not `Send`. The queue allocation and the world both
    // outlive the two threads (they are joined before either is freed), so the
    // usize round trip is the test harness crossing the thread boundary, not a
    // second owner of the memory.
    let hdr_addr = queue.hdr as usize;
    let world_addr = world as usize;
    let producer_hdr_addr = hdr_addr;
    let consumer_hdr_addr = hdr_addr;
    let consumer_world_addr = world_addr;
    let produced = Arc::new(AtomicU64::new(0));
    let stop = Arc::new(AtomicBool::new(false));
    let produced_producer = Arc::clone(&produced);
    let stop_consumer = Arc::clone(&stop);

    let producer = thread::spawn(move || {
        let hdr = producer_hdr_addr as *mut mps_core::rapier::ffi::force_queue::ForceQueueHeader;
        // Three full wraps of an 8-slot queue. The producer waits until the
        // consumer has drained a wrap before publishing the next one, which is
        // the Java contract: never let `head - tail` exceed `capacity`.
        for wrap in 0..3u64 {
            for _slot in 0..capacity {
                java_enqueue(hdr, handle, (1.0, 0.0, 0.0), (0.0, 0.0, 0.0));
                produced_producer.fetch_add(1, Ordering::Release);
                let _ = wrap;
            }
            let published = (wrap + 1) * capacity;
            while load_u64(unsafe { core::ptr::addr_of!((*hdr).tail) }) != published {
                thread::yield_now();
            }
        }
        stop.store(true, Ordering::Release);
    });

    let consumer = thread::spawn(move || {
        let hdr = consumer_hdr_addr as *mut mps_core::rapier::ffi::force_queue::ForceQueueHeader;
        let world = consumer_world_addr as *mut mps_core::rapier::ffi::types::WorldHandle;
        while !stop_consumer.load(Ordering::Acquire)
            || load_u64(unsafe { core::ptr::addr_of!((*hdr).tail) })
                != load_u64(unsafe { core::ptr::addr_of!((*hdr).head) })
        {
            let ret = rigid_body_consume_force_queue(world, hdr);
            assert_eq!(ret, ERR_OK);
            thread::yield_now();
        }
    });

    producer.join().expect("producer thread");
    consumer.join().expect("consumer thread");

    assert_eq!(produced.load(Ordering::Acquire), 24);
    assert_eq!(user_force_of(world, handle), (24.0, 0.0, 0.0));
    let hdr = queue.hdr;
    // Three wraps of an 8-slot ring: the producer bumps `generation` once per
    // wrap. It is an ABA token, not a cursor, so the consumer ignores it.
    assert_eq!(
        load_u64(unsafe { core::ptr::addr_of!((*hdr).generation) }),
        3
    );
    assert_eq!(load_u64(unsafe { core::ptr::addr_of!((*hdr).head) }), 24);
    assert_eq!(load_u64(unsafe { core::ptr::addr_of!((*hdr).tail) }), 24);
    world_destroy(world);
}

#[test]
fn force_queue_generation_counter_wraps_past_u64_max() {
    use java_side::{
        alloc_queue, java_enqueue, load_u64, spawn_dynamic_body, store_u64, user_force_of,
    };
    use mps_core::rapier::error::ERR_OK;
    use mps_core::rapier::ffi::force_queue::rigid_body_consume_force_queue;
    use mps_core::rapier::ffi::types::Bool;
    use mps_core::rapier::rigid_body::rigid_body_reset_force;
    use mps_core::rapier::world::world_destroy;

    let (world, handle) = spawn_dynamic_body();
    // Capacity 1: every published slot wraps `head` through 0, so the producer
    // bumps `generation` on every enqueue. Seeding it at `u64::MAX - 1` forces
    // the counter through the unsigned wrap inside this test.
    let queue = alloc_queue(1, 7);
    let hdr = queue.hdr;
    store_u64(
        unsafe { core::ptr::addr_of_mut!((*hdr).generation) },
        u64::MAX - 1,
    );

    java_enqueue(hdr, handle, (4.0, 0.0, 0.0), (0.0, 0.0, 0.0));
    assert_eq!(
        load_u64(unsafe { core::ptr::addr_of!((*hdr).generation) }),
        u64::MAX
    );
    assert_eq!(rigid_body_consume_force_queue(world, hdr), ERR_OK);
    assert_eq!(user_force_of(world, handle), (4.0, 0.0, 0.0));

    // The wrap itself. A consumer that treated `generation` as a cursor would
    // stall or reject this cycle; it is only an ABA token, so the force lands.
    rigid_body_reset_force(world, handle, Bool::FALSE);
    java_enqueue(hdr, handle, (9.0, 1.0, 0.0), (0.0, 0.0, 0.0));
    assert_eq!(
        load_u64(unsafe { core::ptr::addr_of!((*hdr).generation) }),
        0
    );
    assert_eq!(rigid_body_consume_force_queue(world, hdr), ERR_OK);
    assert_eq!(user_force_of(world, handle), (9.0, 1.0, 0.0));
    unsafe {
        assert_eq!(load_u64(core::ptr::addr_of!((*hdr).head)), 2);
        assert_eq!(load_u64(core::ptr::addr_of!((*hdr).tail)), 2);
        world_destroy(world);
    }
}

#[test]
fn force_queue_torque_only_versus_force_only() {
    use java_side::{alloc_queue, java_enqueue, spawn_dynamic_body, user_force_of};
    use mps_core::rapier::error::ERR_OK;
    use mps_core::rapier::ffi::force_queue::rigid_body_consume_force_queue;
    use mps_core::rapier::rigid_body::{rigid_body_get_angvel, rigid_body_get_linvel};
    use mps_core::rapier::world::{world_destroy, world_step};

    // Torque-only: stride 7 carries a torque and a zero force. There is no
    // `rigid_body_get_torque` export, so the torque is observed after one step
    // as a non-zero angular velocity. The linear force must stay zero.
    let (torque_world, torque_body) = spawn_dynamic_body();
    let torque_queue = alloc_queue(4, 7);
    java_enqueue(
        torque_queue.hdr,
        torque_body,
        (0.0, 0.0, 0.0),
        (0.0, 12.0, 0.0),
    );
    assert_eq!(
        rigid_body_consume_force_queue(torque_world, torque_queue.hdr),
        ERR_OK
    );
    assert_eq!(user_force_of(torque_world, torque_body), (0.0, 0.0, 0.0));
    world_step(torque_world, 1.0 / 60.0);
    let angvel = rigid_body_get_angvel(torque_world, torque_body);
    assert!(
        angvel.y.abs() > 0.0,
        "a torque-only slot must spin the body, got {angvel:?}"
    );
    assert_eq!((angvel.x, angvel.z), (0.0, 0.0));

    // Force-only: stride 6 has no torque words at all. The same step must
    // change linear velocity and leave angular velocity at zero. The torque
    // triple passed to the producer is deliberately non-zero and must be ignored.
    let (force_world, force_body) = spawn_dynamic_body();
    let force_queue = alloc_queue(4, 6);
    java_enqueue(
        force_queue.hdr,
        force_body,
        (30.0, 0.0, 0.0),
        (99.0, 99.0, 99.0),
    );
    assert_eq!(
        rigid_body_consume_force_queue(force_world, force_queue.hdr),
        ERR_OK
    );
    assert_eq!(user_force_of(force_world, force_body), (30.0, 0.0, 0.0));
    world_step(force_world, 1.0 / 60.0);
    let angvel = rigid_body_get_angvel(force_world, force_body);
    assert_eq!(
        (angvel.x, angvel.y, angvel.z),
        (0.0, 0.0, 0.0),
        "stride 6 must ignore the torque the producer tried to write"
    );
    let linvel = rigid_body_get_linvel(force_world, force_body);
    assert!(linvel.x > 0.0, "a force-only slot must move the body");

    world_destroy(torque_world);
    world_destroy(force_world);
}

#[test]
fn force_queue_proptest_replay_matches_expected_force() {
    use java_side::{
        alloc_queue, expected_force, replay, script_from_seed, spawn_dynamic_body, user_force_of,
    };
    use mps_core::rapier::world::world_destroy;

    // 32 seeds cover the cancel and pause branches without turning the
    // integration test into a fuzz run. Each seed is replayed twice.
    for seed in 1u64..33 {
        let ops = script_from_seed(seed, 6);
        let expect = expected_force(&ops);
        let mut observed = [0.0; 2];
        for result in &mut observed {
            let (world, handle) = spawn_dynamic_body();
            // 16 slots: 6 enqueues never wrap, so `head` stays a plain counter
            // and the cancel index matches the model.
            let queue = alloc_queue(16, 6);
            replay(world, queue.hdr, handle, &ops);
            *result = user_force_of(world, handle).0;
            world_destroy(world);
        }
        assert_eq!(observed[0], observed[1], "seed {seed} is not deterministic");
        assert_eq!(observed[0], expect, "seed {seed} diverged from the model");
    }
}

#[test]
fn force_queue_ffi_guard_turns_a_panic_into_err_internal() {
    use mps_core::rapier::error::{ERR_INTERNAL, ffi_guard, last_error_clear, last_error_code};
    use std::panic::{AssertUnwindSafe, catch_unwind};

    // The consumer entry point is wrapped in `ffi_guard` (see
    // `rigid_body_consume_force_queue`). A panic inside that closure must come
    // back as `ERR_INTERNAL` and a thread-local "internal panic", never as an
    // unwind across the C ABI. Driving the guard directly is the panic-barrier
    // contract: the queue consumer cannot be made to panic on demand without a
    // corrupt header, and a corrupt header is rejected before any body is touched.
    last_error_clear();
    let code = ffi_guard(ERR_INTERNAL, || -> u32 {
        panic!("force queue consumer panicked")
    });
    assert_eq!(code, ERR_INTERNAL);
    assert_eq!(last_error_code(), ERR_INTERNAL);

    // And the barrier really does swallow the unwind: `catch_unwind` around the
    // guarded call observes `Ok`, not the panic payload.
    let observed = catch_unwind(AssertUnwindSafe(|| {
        ffi_guard(ERR_INTERNAL, || -> u32 {
            panic!("second force queue panic")
        })
    }));
    assert_eq!(observed.ok(), Some(ERR_INTERNAL));
    last_error_clear();
}
