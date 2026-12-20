//! Parameter sweep for the two-balloon brittle experiment.
//!
//! Run from the workspace root:
//! `cargo run --release -p mps-test --example balloon_sweep`

use mps_core::rapier::balloon::{BalloonDesc, soft_balloon_create};
use mps_core::rapier::ffi::{Bool, Vec3};
use mps_core::rapier::soft_body::{
    soft_body_particle_count, soft_body_read_edges, soft_body_set_cross_collision,
    soft_body_set_particle_velocity, soft_body_set_tear_strain,
};
use mps_core::rapier::world::{world_create, world_destroy, world_step};

fn edge_count(world: *const mps_core::rapier::ffi::WorldHandle, id: u32) -> u32 {
    soft_body_read_edges(world, id, std::ptr::null_mut(), 0)
}

fn run(tear: f64, speed: f64, pressure: f64) -> (u32, [u32; 6], u32) {
    let world = world_create(Vec3::default());
    let make = |x: f64| BalloonDesc {
        rings: 10,
        segments: 20,
        center: Vec3 { x, y: 0.0, z: 0.0 },
        radius: 2.0,
        particle_mass: 0.02,
        edge_compliance: 1.0e-3,
        pressure,
        iterations: 8,
    };
    let a = soft_balloon_create(world, make(-3.0));
    let b = soft_balloon_create(world, make(3.0));
    assert_ne!(a, u32::MAX);
    assert_ne!(b, u32::MAX);
    assert_eq!(soft_body_set_tear_strain(world, a, tear, 1), Bool::TRUE);
    assert_eq!(soft_body_set_tear_strain(world, b, tear, 1), Bool::TRUE);
    assert_eq!(
        soft_body_set_cross_collision(world, a, 0.25, 0.0),
        Bool::TRUE
    );
    assert_eq!(
        soft_body_set_cross_collision(world, b, 0.25, 0.0),
        Bool::TRUE
    );
    for (id, vx) in [(a, speed), (b, -speed)] {
        for i in 0..soft_body_particle_count(world, id) {
            let _ = soft_body_set_particle_velocity(world, id, i, vx, 0.0, 0.0);
        }
    }

    let full = edge_count(world, a) + edge_count(world, b);
    let mut first_tear = 0;
    let mut samples = [0u32; 6];
    let sample_at = [15usize, 22, 30, 45, 60, 90];
    for frame in 0..=120 {
        world_step(world, 1.0 / 120.0);
        let e = edge_count(world, a) + edge_count(world, b);
        if first_tear == 0 && e < full {
            first_tear = frame as u32;
        }
        if let Some(idx) = sample_at.iter().position(|&f| f == frame) {
            samples[idx] = e;
        }
    }
    world_destroy(world);
    (first_tear, samples, full)
}

fn main() {
    println!("tear  speed  first_tear  edges@[15,22,30,45,60,90]");
    for tear in [0.01, 0.02, 0.04, 0.08, 0.16] {
        let (first, samples, full) = run(tear, 6.0, 0.0);
        println!(
            "{tear:>4.2}  {speed:>4.1}  {first:>10}  {:?} / {full}",
            samples,
            speed = 6.0
        );
    }
    for tear in [0.02, 0.04, 0.08] {
        let (first, samples, full) = run(tear, 3.0, 0.0);
        println!(
            "{tear:>4.2}  {speed:>4.1}  {first:>10}  {:?} / {full}",
            samples,
            speed = 3.0
        );
    }
}
