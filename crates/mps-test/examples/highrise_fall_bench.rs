//! 10,000 human-shaped dynamic capsules along the four sides of a 300 m
//! high-rise tower fall to a ground plane, with per-step timing.
//!
//! Run from the workspace root in release mode:
//! `cargo run --release -p mps-test --example highrise_fall_bench`
//!
//! Optional arguments: `highrise_fall_bench [steps]` (default 540 = 9 s at
//! dt = 1/60 s). Set `HF_NO_CSV=1` to skip the trajectory CSV;
//! `HF_CSV` overrides its path (default `target/merge/highrise_frames.csv`).
//! `RAYON_NUM_THREADS` selects the rayon thread count, so the same binary can
//! be run single-threaded and multi-threaded. The run measures the full
//! `world_step` pipeline: gravity, capsule-vs-cuboid and capsule-vs-ground
//! collision detection, contacts and the solver.

use std::fs::File;
use std::io::{BufWriter, Write};
use std::ptr;
use std::time::Instant;

use mps_core::rapier::collider::{
    collider_builder_build, collider_builder_create, collider_builder_create_halfspace,
    collider_builder_destroy, collider_builder_set_friction, collider_builder_set_restitution,
    world_insert_collider,
};
use mps_core::rapier::collision_mode::world_insert_default_collider;
use mps_core::rapier::ffi::{BodyStatus, Bool, Vec3};
use mps_core::rapier::parallel::thread_count;
use mps_core::rapier::rigid_body::{
    rigid_body_builder_build, rigid_body_builder_create, rigid_body_builder_set_additional_mass,
    rigid_body_builder_set_can_sleep, rigid_body_builder_set_linvel,
    rigid_body_builder_set_translation, rigid_body_get_translation_out, world_insert_rigid_body,
};
use mps_core::rapier::world::{world_create, world_destroy, world_step};

const FLOORS: usize = 100;
const SIDES: usize = 4;
const PER_SIDE: usize = 25;
const BODY_COUNT: usize = FLOORS * SIDES * PER_SIDE;
const FLOOR_HEIGHT: f64 = 3.0;
const BASE_FLOOR_Y: f64 = 2.0;
const SIDE_SPACING: f64 = 0.8;
const TOWER_HALF: f64 = 10.0;
const TOWER_HEIGHT: f64 = 300.0;
const CAPSULE_HALF_HEIGHT: f64 = 0.65;
const CAPSULE_RADIUS: f64 = 0.225;
const PERSON_MASS: f64 = 70.0;
const OUTWARD_SPEED: f64 = 3.0;
const GRAVITY: f64 = 9.81;
const DT: f64 = 1.0 / 60.0;
const DEFAULT_STEPS: usize = 540;
const SAMPLE_EVERY: usize = 6;

fn side_of(index: usize) -> usize {
    (index % (SIDES * PER_SIDE)) / PER_SIDE
}

fn initial_state(index: usize) -> (Vec3, Vec3) {
    let floor = index / (SIDES * PER_SIDE);
    let side = side_of(index);
    let slot = index % PER_SIDE;
    let along = -((PER_SIDE as f64 - 1.0) / 2.0) * SIDE_SPACING + slot as f64 * SIDE_SPACING;
    let y = BASE_FLOOR_Y + floor as f64 * FLOOR_HEIGHT;
    let offset = TOWER_HALF + CAPSULE_RADIUS + 0.125;
    match side {
        0 => (
            Vec3 {
                x: -offset,
                y,
                z: along,
            },
            Vec3 {
                x: -OUTWARD_SPEED,
                y: 0.0,
                z: 0.0,
            },
        ),
        1 => (
            Vec3 {
                x: offset,
                y,
                z: along,
            },
            Vec3 {
                x: OUTWARD_SPEED,
                y: 0.0,
                z: 0.0,
            },
        ),
        2 => (
            Vec3 {
                x: along,
                y,
                z: offset,
            },
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: OUTWARD_SPEED,
            },
        ),
        _ => (
            Vec3 {
                x: along,
                y,
                z: -offset,
            },
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: -OUTWARD_SPEED,
            },
        ),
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

fn write_sample(
    writer: &mut BufWriter<File>,
    step: usize,
    handles: &[u64],
    world: *const mps_core::rapier::ffi::WorldHandle,
) -> std::io::Result<()> {
    let t = step as f64 * DT;
    for (index, &handle) in handles.iter().enumerate() {
        let mut pose = Vec3::default();
        rigid_body_get_translation_out(world, handle, &mut pose);
        writeln!(
            writer,
            "{t:.4},{index},{},{:.3},{:.3},{:.3}",
            side_of(index),
            pose.x,
            pose.y,
            pose.z
        )?;
    }
    Ok(())
}

fn main() {
    let mut args = std::env::args().skip(1);
    let steps: usize = args
        .next()
        .and_then(|value| value.parse().ok())
        .unwrap_or(DEFAULT_STEPS);
    assert!(steps > 0, "steps must be positive");
    let csv_path = std::env::var("HF_CSV").unwrap_or_else(|_| {
        std::path::Path::new("target/merge/highrise_frames.csv")
            .to_string_lossy()
            .into_owned()
    });
    let write_csv = std::env::var("HF_NO_CSV").is_err();

    let world = world_create(Vec3 {
        x: 0.0,
        y: -GRAVITY,
        z: 0.0,
    });
    assert!(!world.is_null(), "world_create failed");

    let create_start = Instant::now();

    // Static ground: a half-space with an upward normal at y = 0.
    let ground_builder = collider_builder_create_halfspace(Vec3 {
        x: 0.0,
        y: 1.0,
        z: 0.0,
    });
    assert!(!ground_builder.is_null(), "ground builder failed");
    collider_builder_set_friction(ground_builder, 0.6);
    let ground = world_insert_collider(world, collider_builder_build(ground_builder));
    assert_ne!(ground, 0, "ground insertion failed");

    // Static tower: a 20 m x 300 m x 20 m cuboid whose top is the roof at 300 m.
    let tower_builder = rigid_body_builder_create(BodyStatus::Fixed as u32);
    assert!(!tower_builder.is_null(), "tower body builder failed");
    rigid_body_builder_set_translation(
        tower_builder,
        Vec3 {
            x: 0.0,
            y: TOWER_HEIGHT * 0.5,
            z: 0.0,
        },
    );
    let tower_body = world_insert_rigid_body(world, rigid_body_builder_build(tower_builder));
    assert_ne!(tower_body, 0, "tower body insertion failed");
    let tower_collider = collider_builder_create(
        1,
        Vec3 {
            x: TOWER_HALF,
            y: TOWER_HEIGHT * 0.5,
            z: TOWER_HALF,
        },
    );
    assert!(!tower_collider.is_null(), "tower collider builder failed");
    collider_builder_set_friction(tower_collider, 0.7);
    collider_builder_set_restitution(tower_collider, 0.0);
    let tower = world_insert_default_collider(world, tower_body, tower_collider, ptr::null());
    assert_ne!(tower, 0, "tower collider insertion failed");
    collider_builder_destroy(tower_collider);

    // One shared capsule builder: half segment height 0.65 m plus radius
    // 0.225 m, so each body is 1.75 m tall and 0.45 m wide.
    let person_collider = collider_builder_create(
        2,
        Vec3 {
            x: CAPSULE_HALF_HEIGHT,
            y: CAPSULE_RADIUS,
            z: 0.0,
        },
    );
    assert!(!person_collider.is_null(), "person collider builder failed");
    collider_builder_set_friction(person_collider, 0.45);
    collider_builder_set_restitution(person_collider, 0.05);

    let mut handles = Vec::with_capacity(BODY_COUNT);
    for index in 0..BODY_COUNT {
        let (position, velocity) = initial_state(index);
        let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        assert!(!builder.is_null(), "person body builder failed");
        rigid_body_builder_set_additional_mass(builder, PERSON_MASS);
        rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
        rigid_body_builder_set_translation(builder, position);
        rigid_body_builder_set_linvel(builder, velocity);
        let memory = rigid_body_builder_build(builder);
        assert!(!memory.is_null(), "person body build failed");
        let handle = world_insert_rigid_body(world, memory);
        assert_ne!(handle, 0, "person body insertion failed");
        let collider = world_insert_default_collider(world, handle, person_collider, ptr::null());
        assert_ne!(collider, 0, "person collider insertion failed");
        handles.push(handle);
    }
    collider_builder_destroy(person_collider);
    let creation_ms = create_start.elapsed().as_secs_f64() * 1.0e3;

    println!(
        "MPS high-rise fall: {BODY_COUNT} capsules ({PERSON_MASS:.0} kg, {:.2} m tall) on a \
         {TOWER_HEIGHT:.0} m tower, gravity -{GRAVITY} m/s^2, dt {DT:.6} s, steps {steps} \
         ({:.1} s), {} rayon thread(s)",
        (CAPSULE_HALF_HEIGHT + CAPSULE_RADIUS) * 2.0,
        steps as f64 * DT,
        thread_count()
    );
    println!(
        "  creation {creation_ms:.1} ms total ({:.2} us/body); {} bodies, {} colliders",
        creation_ms * 1.0e3 / BODY_COUNT as f64,
        BODY_COUNT,
        BODY_COUNT + 2
    );

    let mut writer = if write_csv {
        let path = std::path::Path::new(&csv_path);
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent).expect("create CSV directory");
        }
        let file = File::create(path).expect("create CSV file");
        let mut writer = BufWriter::new(file);
        writeln!(writer, "t_s,body,side,x_m,y_m,z_m").expect("write CSV header");
        if steps >= SAMPLE_EVERY {
            write_sample(&mut writer, 0, &handles, world).expect("write initial CSV sample");
        }
        Some(writer)
    } else {
        None
    };

    let mut samples = Vec::with_capacity(steps);
    for step in 1..=steps {
        let start = Instant::now();
        world_step(world, DT);
        samples.push(start.elapsed().as_nanos() as u64);
        if let Some(ref mut writer) = writer
            && (step % SAMPLE_EVERY == 0 || step == steps)
        {
            write_sample(writer, step, &handles, world).expect("write CSV sample");
        }
    }
    if let Some(mut writer) = writer {
        writer.flush().expect("flush CSV");
        println!("  wrote {csv_path}");
    }

    let stats = step_stats(&mut samples);
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let mut on_ground = 0usize;
    for &handle in &handles {
        let mut pose = Vec3::default();
        rigid_body_get_translation_out(world, handle, &mut pose);
        min_y = min_y.min(pose.y);
        max_y = max_y.max(pose.y);
        if pose.y < 1.5 {
            on_ground += 1;
        }
    }
    println!(
        "  step mean {:.3} ms, median {:.3} ms, p95 {:.3} ms, max {:.3} ms; total {:.1} ms",
        stats.mean_ms, stats.median_ms, stats.p95_ms, stats.max_ms, stats.total_ms
    );
    println!(
        "  {:.2} M body-steps/s, {:.3} us/body-step; final y range [{:.3}, {:.3}] m, \
         {on_ground} bodies below 1.5 m",
        BODY_COUNT as f64 * steps as f64 / (stats.total_ms / 1.0e3) / 1.0e6,
        stats.total_ms * 1.0e3 / (BODY_COUNT as f64 * steps as f64),
        min_y,
        max_y
    );

    world_destroy(world);
}
