//! Dump a two-brittle-balloon collision to CSV for offline rendering.
//!
//! Run from the workspace root:
//! `cargo run --release -p mps-test --example balloon_collision_dump`
//!
//! Output: `target/merge/balloon_frames.csv`
//! Lines:
//!   `P,frame,body,index,x,y,z`
//!   `E,frame,body,a,b`

use std::fs::File;
use std::io::{BufWriter, Write};

use mps_core::rapier::balloon::{BalloonDesc, soft_balloon_create};
use mps_core::rapier::ffi::{Bool, Vec3};
use mps_core::rapier::soft_body::{
    soft_body_particle_count, soft_body_read_edges, soft_body_read_particles,
    soft_body_set_cross_collision, soft_body_set_particle_velocity, soft_body_set_tear_strain,
};
use mps_core::rapier::world::{world_create, world_destroy, world_step};

const FRAMES: usize = 180;

fn main() -> std::io::Result<()> {
    std::fs::create_dir_all("target/merge")?;
    let out_path = std::env::var("BALLOON_CSV")
        .unwrap_or_else(|_| "target/merge/balloon_frames.csv".to_string());
    let tear = std::env::var("BALLOON_TEAR")
        .ok()
        .and_then(|s| s.parse::<f64>().ok())
        .unwrap_or(0.04);
    let mut out = BufWriter::new(File::create(&out_path)?);

    let world = world_create(Vec3::default());
    assert!(!world.is_null());

    let make = |x: f64| BalloonDesc {
        rings: 10,
        segments: 20,
        center: Vec3 { x, y: 0.0, z: 0.0 },
        radius: 2.0,
        particle_mass: 0.02,
        edge_compliance: 1.0e-3,
        pressure: 0.0,
        iterations: 8,
    };
    let a = soft_balloon_create(world, make(-3.0));
    let b = soft_balloon_create(world, make(3.0));
    assert_ne!(a, u32::MAX);
    assert_ne!(b, u32::MAX);

    // "Very brittle": snap past 1% stretch.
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

    // Drive the shells into each other.
    for (id, vx) in [(a, 6.0), (b, -6.0)] {
        let n = soft_body_particle_count(world, id);
        assert_ne!(n, u32::MAX);
        for i in 0..n {
            assert_eq!(
                soft_body_set_particle_velocity(world, id, i, vx, 0.0, 0.0),
                Bool::TRUE
            );
        }
    }

    for frame in 0..FRAMES {
        world_step(world, 1.0 / 120.0);

        for (body, id) in [(0u8, a), (1u8, b)] {
            let n = soft_body_particle_count(world, id) as usize;
            let mut pos = vec![Vec3::default(); n];
            let read = soft_body_read_particles(
                world,
                id,
                pos.as_mut_ptr(),
                std::ptr::null_mut(),
                n as u32,
            );
            assert_eq!(read, n as u32);
            for (i, p) in pos.iter().enumerate() {
                writeln!(out, "P,{frame},{body},{i},{},{},{}", p.x, p.y, p.z)?;
            }

            let edge_count = soft_body_read_edges(world, id, std::ptr::null_mut(), 0) as usize;
            let mut edges = vec![0u32; edge_count * 2];
            let read_edges =
                soft_body_read_edges(world, id, edges.as_mut_ptr(), (edge_count * 2) as u32);
            assert_eq!(read_edges as usize, edge_count);
            for e in edges.as_chunks::<2>().0 {
                writeln!(out, "E,{frame},{body},{},{}", e[0], e[1])?;
            }
        }
    }

    out.flush()?;
    world_destroy(world);
    println!("wrote {out_path} (tear={tear})");
    Ok(())
}
