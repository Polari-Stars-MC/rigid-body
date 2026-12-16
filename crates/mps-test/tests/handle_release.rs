//! The handle shells leak, but the real world and builder objects must not.
//!
//! `mps_cosmos::ffi` hands out tiny shell addresses that are retired forever;
//! the real `Box<CosmosWorld>` / `Box<CosmosRigidBodyBuilder>` behind each
//! shell is released when the handle is destroyed or consumed. The registry
//! tests can prove stale handles are rejected, but they cannot see whether the
//! bytes of the real object were actually returned to the allocator: the old
//! "quarantine the shell, drop in place" implementation passed every
//! stale-handle test while retaining every real object allocation forever.
//!
//! This test installs a counting `GlobalAlloc` around `System` and measures the
//! live-byte delta across one destroy cycle for each object kind. The shell
//! allocations (one small layout per handle, never freed) and one-time registry
//! capacity growth remain in the delta; the real-object sizes dominate them by
//! orders of magnitude. The test binary contains exactly one `#[test]`, so no
//! sibling test allocates on another thread while the counter is sampled.

use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicUsize, Ordering};

use mps_cosmos::bodies::CosmosRigidBodyBuilder;
use mps_cosmos::ffi::{
    cosmos_builder_destroy, cosmos_builder_is_registered, cosmos_handle_shell_alignment,
    cosmos_handle_shell_bytes, cosmos_satellite_builder, cosmos_world_create, cosmos_world_destroy,
    cosmos_world_dynamic_body_snapshot_count, cosmos_world_insert_body, cosmos_world_is_registered,
};
use mps_cosmos::world::CosmosWorld;
use mps_formula::error::{ERR_INVALID_ARGUMENT, clear_error, error_code};

/// Bytes currently handed out by the counting allocator.
static LIVE_BYTES: AtomicUsize = AtomicUsize::new(0);

/// Delegates every request to `System` while tracking the requested byte sizes.
struct CountingAllocator;

// SAFETY: every method forwards the exact pointer/layout to `System`, which is
// the platform allocator. The atomic counter is unrelated to allocation safety.
unsafe impl GlobalAlloc for CountingAllocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let ptr = unsafe { System.alloc(layout) };
        if !ptr.is_null() {
            LIVE_BYTES.fetch_add(layout.size(), Ordering::SeqCst);
        }
        ptr
    }

    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        let ptr = unsafe { System.alloc_zeroed(layout) };
        if !ptr.is_null() {
            LIVE_BYTES.fetch_add(layout.size(), Ordering::SeqCst);
        }
        ptr
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) };
        LIVE_BYTES.fetch_sub(layout.size(), Ordering::SeqCst);
    }

    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        let resized = unsafe { System.realloc(ptr, layout, new_size) };
        if !resized.is_null() {
            let old_size = layout.size();
            if new_size >= old_size {
                LIVE_BYTES.fetch_add(new_size - old_size, Ordering::SeqCst);
            } else {
                LIVE_BYTES.fetch_sub(old_size - new_size, Ordering::SeqCst);
            }
        }
        resized
    }
}

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

/// A satellite builder with parameters valid for the FFI constructor.
fn satellite_builder(index: usize) -> *mut CosmosRigidBodyBuilder {
    cosmos_satellite_builder(1.0, index as f64, 0.0, 0.0, 0.0, 0.0, 0.0, 0.1)
}

#[test]
fn destroying_handles_releases_the_real_objects() {
    // Warm every one-time allocation outside the measured windows: LazyLock
    // registries, their initial hash-table capacity, and rapier's per-process
    // initialization done by the first world/body creation.
    let warm_world = cosmos_world_create(0.01, 4, 1, 1, 1, 0.0);
    assert!(!warm_world.is_null());
    let warm_builder = satellite_builder(0);
    assert!(!warm_builder.is_null());
    assert_ne!(cosmos_world_insert_body(warm_world, warm_builder), 0);
    assert_eq!(cosmos_world_dynamic_body_snapshot_count(warm_world), 1);
    cosmos_world_destroy(warm_world);
    let warm_unused_builder = satellite_builder(0);
    assert!(!warm_unused_builder.is_null());
    cosmos_builder_destroy(warm_unused_builder);
    clear_error();

    let (world_shell_bytes, builder_shell_bytes) = cosmos_handle_shell_bytes();
    let (world_shell_align, builder_shell_align) = cosmos_handle_shell_alignment();
    let real_world_bytes = std::mem::size_of::<CosmosWorld>();
    let real_builder_bytes = std::mem::size_of::<CosmosRigidBodyBuilder>();
    let real_world_align = std::mem::align_of::<CosmosWorld>();
    let real_builder_align = std::mem::align_of::<CosmosRigidBodyBuilder>();
    assert!(world_shell_align >= real_world_align);
    assert!(builder_shell_align >= real_builder_align);

    // --- World cycle: create, insert four real bodies, destroy. ---
    // The four builders are consumed by insertion and each leaves only its
    // shell; the world destroy must return the real world plus every nested
    // rapier allocation. The live-set hash tables were warmed above and do not
    // grow for four transient entries, so the residual is shells only.
    let before_world = LIVE_BYTES.load(Ordering::SeqCst);
    let world = cosmos_world_create(0.01, 4, 1, 1, 1, 0.0);
    assert!(!world.is_null());
    let mut body_handles = [0u64; 4];
    for (index, slot) in body_handles.iter_mut().enumerate() {
        let builder = satellite_builder(index);
        assert!(!builder.is_null());
        let body = cosmos_world_insert_body(world, builder);
        assert_ne!(body, 0);
        *slot = body;
    }
    assert_eq!(cosmos_world_dynamic_body_snapshot_count(world), 4);
    assert!(cosmos_world_is_registered(world));
    cosmos_world_destroy(world);
    let after_world = LIVE_BYTES.load(Ordering::SeqCst);
    let world_net = after_world.saturating_sub(before_world);

    // The destroyed handle stays rejected and its queries fail without
    // touching a freed object. This runs after the measurement window.
    assert!(!cosmos_world_is_registered(world));
    clear_error();
    assert_eq!(cosmos_world_dynamic_body_snapshot_count(world), 0);
    assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
    clear_error();

    // --- Builder cycle: 1,000 builders alive together, then destroyed. ---
    // With the counting allocator, the old "quarantine the real allocation"
    // implementation retains 1,000 * real_builder_bytes here; the shell design
    // retains only 1,000 shells plus the transient live-set capacity.
    const BUILDER_COUNT: usize = 1_000;
    let before_builders = LIVE_BYTES.load(Ordering::SeqCst);
    let mut builder_handles = [std::ptr::null_mut(); BUILDER_COUNT];
    for (index, slot) in builder_handles.iter_mut().enumerate() {
        let builder = satellite_builder(index);
        assert!(!builder.is_null());
        assert!(cosmos_builder_is_registered(builder));
        *slot = builder;
    }
    for &builder in &builder_handles {
        cosmos_builder_destroy(builder);
        assert!(!cosmos_builder_is_registered(builder));
    }
    let after_builders = LIVE_BYTES.load(Ordering::SeqCst);
    let builder_net = after_builders.saturating_sub(before_builders);

    // A destroyed builder handle is rejected without touching freed memory.
    clear_error();
    cosmos_builder_destroy(builder_handles[0]);
    assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
    clear_error();

    let retained_builder_total = BUILDER_COUNT * real_builder_bytes;
    eprintln!(
        "handle shell layouts: world={world_shell_bytes}B/align {world_shell_align}, \
         builder={builder_shell_bytes}B/align {builder_shell_align}; \
         real layouts: world={real_world_bytes}B/align {real_world_align}, \
         builder={real_builder_bytes}B/align {real_builder_align}; \
         measured net live bytes: world cycle={world_net} (shells 5*{world_shell_bytes}), \
         builder cycle={builder_net} (shells {BUILDER_COUNT}*{builder_shell_bytes}, \
         quarantined real builders would retain {retained_builder_total})"
    );

    assert!(
        world_net < 4_096,
        "destroying the world and inserted builders kept {world_net} live bytes; \
         the real world alone is {real_world_bytes} bytes, so a released object must stay far below 4 KiB"
    );
    assert!(
        world_net < real_world_bytes / 4,
        "world destroy kept {world_net} live bytes, not a small multiple of the {real_world_bytes}-byte real object"
    );
    assert!(
        builder_net < 100 * 1024,
        "destroying {BUILDER_COUNT} builders kept {builder_net} live bytes; \
         quarantining the real builders would retain {retained_builder_total} bytes"
    );
    assert!(
        builder_net * 4 < retained_builder_total,
        "builder destroy kept {builder_net} live bytes, too close to the {retained_builder_total} bytes \
         that retaining the real builders would leak"
    );
}
