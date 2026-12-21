//! Free-fall timing for many distinct dynamic rigid bodies spread over a 3D
//! lattice, with and without ball colliders.
//!
//! Run from the workspace root in release mode:
//! `cargo run --release -p mps-test --example free_fall_bench`
//!
//! Optional arguments: `free_fall_bench [bodies] [measured_steps] [warmup_steps] [variant]`
//! (defaults 10000, 600, 60, and both). `variant` is `none`, `colliders`, or `both`.
//! Counts up to 10000 keep the original 25 x 20 x 20 layout; larger counts use a
//! cubic lattice with `ceil(cbrt(bodies))` cells per side. The world has gravity
//! (0, -9.81, 0), no ground, no joints, no damping and all bodies are kept awake,
//! so the step measures gravity integration plus whatever collider pipeline the
//! variant enables. Bodies sit on a 3 m lattice, so ball colliders never touch.

use std::ptr;
use std::time::Instant;

use mps_core::rapier::collider::{collider_builder_create, collider_builder_destroy};
use mps_core::rapier::collision_mode::world_insert_default_collider;
use mps_core::rapier::ffi::{BodyStatus, Bool, Vec3};
use mps_core::rapier::parallel::thread_count;
use mps_core::rapier::rigid_body::{
    rigid_body_builder_build, rigid_body_builder_create, rigid_body_builder_set_additional_mass,
    rigid_body_builder_set_can_sleep, rigid_body_builder_set_translation,
    rigid_body_get_linvel_out, rigid_body_get_translation_out, world_insert_rigid_body,
};
use mps_core::rapier::world::{world_create, world_destroy, world_step};

const GRAVITY: f64 = 9.81;
const SPACING: f64 = 3.0;
const BALL_RADIUS: f64 = 0.5;
const DEFAULT_BODIES: usize = 10_000;
const DEFAULT_STEPS: usize = 600;
const DT: f64 = 1.0 / 60.0;
fn lattice_dimensions(count: usize) -> (usize, usize, usize) {
    if count <= DEFAULT_BODIES {
        return (25, 20, 20);
    }
    let mut side = 1usize;
    while side.saturating_mul(side).saturating_mul(side).lt(&count) {
        side += 1;
    }
    (side, side, side)
}

fn lattice_position(index: usize, dimensions: (usize, usize, usize)) -> Vec3 {
    let (nx, ny, nz) = dimensions;
    let ix = index / (ny * nz);
    let rem = index % (ny * nz);
    let iy = rem / nz;
    let iz = rem % nz;
    Vec3 {
        x: (ix as f64 - (nx as f64 - 1.0) / 2.0) * SPACING,
        y: 1000.0 + iy as f64 * SPACING,
        z: (iz as f64 - (nz as f64 - 1.0) / 2.0) * SPACING,
    }
}

struct StepStats {
    mean_ms: f64,
    median_ms: f64,
    p95_ms: f64,
    max_ms: f64,
    total_ms: f64,
}

fn step_stats(samples: &mut [u64]) -> StepStats {
    samples.sort_unstable();
    let n = samples.len();
    let total_ns: u64 = samples.iter().sum();
    let p95_index = (n * 95 / 100).min(n - 1);
    StepStats {
        mean_ms: total_ns as f64 / n as f64 / 1.0e6,
        median_ms: samples[n / 2] as f64 / 1.0e6,
        p95_ms: samples[p95_index] as f64 / 1.0e6,
        max_ms: samples[n - 1] as f64 / 1.0e6,
        total_ms: total_ns as f64 / 1.0e6,
    }
}

fn run_case(
    count: usize,
    with_colliders: bool,
    measured_steps: usize,
    warmup_steps: usize,
    label: &str,
) {
    let world = world_create(Vec3 {
        x: 0.0,
        y: -GRAVITY,
        z: 0.0,
    });
    assert!(!world.is_null(), "world_create failed");

    let collider_builder = if with_colliders {
        let builder = collider_builder_create(
            0,
            Vec3 {
                x: BALL_RADIUS,
                y: 0.0,
                z: 0.0,
            },
        );
        assert!(!builder.is_null(), "collider_builder_create failed");
        builder
    } else {
        ptr::null_mut()
    };

    let create_start = Instant::now();
    let dimensions = lattice_dimensions(count);
    let mut handles = Vec::with_capacity(count);
    let mut colliders = 0usize;
    for index in 0..count {
        let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        assert!(!builder.is_null(), "rigid_body_builder_create failed");
        rigid_body_builder_set_additional_mass(builder, 1.0);
        rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
        rigid_body_builder_set_translation(builder, lattice_position(index, dimensions));
        let memory = rigid_body_builder_build(builder);
        assert!(!memory.is_null(), "rigid_body_builder_build failed");
        let handle = world_insert_rigid_body(world, memory);
        assert_ne!(handle, 0, "world_insert_rigid_body failed");
        if with_colliders {
            let collider =
                world_insert_default_collider(world, handle, collider_builder, ptr::null());
            assert_ne!(collider, 0, "world_insert_default_collider failed");
            colliders += 1;
        }
        handles.push(handle);
    }
    let create_elapsed = create_start.elapsed();
    if with_colliders {
        collider_builder_destroy(collider_builder);
    }

    for _ in 0..warmup_steps {
        world_step(world, DT);
    }
    let mut samples = Vec::with_capacity(measured_steps);
    for _ in 0..measured_steps {
        let step_start = Instant::now();
        world_step(world, DT);
        samples.push(step_start.elapsed().as_nanos() as u64);
    }

    let stats = step_stats(&mut samples);
    let mut first_pos = Vec3::default();
    let mut first_vel = Vec3::default();
    rigid_body_get_translation_out(world, handles[0], &mut first_pos);
    rigid_body_get_linvel_out(world, handles[0], &mut first_vel);
    let initial = lattice_position(0, dimensions);
    let simulated_s = (warmup_steps + measured_steps) as f64 * DT;
    let body_steps = count as f64 * measured_steps as f64;

    println!(
        "[{label}] bodies {count}, colliders {colliders}, measured steps {measured_steps}, \
         dt {DT:.6} s, warmup {warmup_steps} steps, simulated {simulated_s:.3} s"
    );
    println!(
        "  creation {:.2} ms total ({:.2} us/body); step mean {:.4} ms, median {:.4} ms, \
         p95 {:.4} ms, max {:.4} ms; total {:.1} ms",
        create_elapsed.as_secs_f64() * 1.0e3,
        create_elapsed.as_secs_f64() * 1.0e6 / count as f64,
        stats.mean_ms,
        stats.median_ms,
        stats.p95_ms,
        stats.max_ms,
        stats.total_ms
    );
    println!(
        "  {:.1} steps/s, {:.3} M body-steps/s, {:.4} us/body-step; body0 dy {:.2} m, \
         vy {:.2} m/s after {:.3} s",
        measured_steps as f64 / (stats.total_ms / 1.0e3),
        body_steps / (stats.total_ms / 1.0e3) / 1.0e6,
        stats.total_ms * 1.0e3 / body_steps,
        first_pos.y - initial.y,
        first_vel.y,
        simulated_s
    );

    world_destroy(world);
}

fn main() {
    let mut args = std::env::args().skip(1);
    let bodies: usize = args
        .next()
        .and_then(|value| value.parse().ok())
        .unwrap_or(DEFAULT_BODIES);
    let steps: usize = args
        .next()
        .and_then(|value| value.parse().ok())
        .unwrap_or(DEFAULT_STEPS);
    let warmup: usize = args
        .next()
        .and_then(|value| value.parse().ok())
        .unwrap_or(if bodies >= 1_000_000 { 2 } else { 60 });
    let variant = args.next().unwrap_or_else(|| "both".to_string());
    assert!(bodies > 0, "bodies must be positive");
    assert!(steps > 0, "measured steps must be positive");
    assert!(
        matches!(variant.as_str(), "none" | "colliders" | "both"),
        "variant must be none, colliders or both"
    );

    println!(
        "MPS free-fall benchmark: gravity -{GRAVITY} m/s^2, no ground, no contacts, \
         awake bodies, release profile expected, {} rayon thread(s)",
        thread_count()
    );
    if variant == "none" || variant == "both" {
        run_case(bodies, false, steps, warmup, "no colliders");
    }
    if variant == "colliders" || variant == "both" {
        run_case(bodies, true, steps, warmup, "ball colliders");
    }
    if bodies == DEFAULT_BODIES && std::env::var("FF_NO_SCALING").is_err() {
        run_case(1_000, false, steps, warmup, "no colliders, scaling");
        run_case(1_000, true, steps, warmup, "ball colliders, scaling");
    }
}
