//! Solid (volumetric tetrahedral) soft spheres colliding, dumped to CSV.
//!
//! Run from the workspace root:
//! `cargo run --release -p mps-test --example solid_ball_dump`
//!
//! Output: `target/merge/solid_ball_frames.csv`
//! Lines: `P,frame,body,index,x,y,z` and `T,frame,body,a,b,c`

use std::collections::{HashMap, HashSet};
use std::fs::File;
use std::io::{BufWriter, Write};

use mps_core::rapier::ffi::{Bool, Vec3};
use mps_core::rapier::soft_body::{
    soft_body_add_triangle, soft_body_build_tetra_mesh, soft_body_particle_count,
    soft_body_read_edges, soft_body_read_particles, soft_body_read_triangles,
    soft_body_set_cross_collision, soft_body_set_particle_velocity, soft_body_set_tear_strain,
};
use mps_core::rapier::world::{world_create, world_destroy, world_step};

const RADIUS: f64 = 2.0;
const SPACING: f64 = 0.35;
const FRAMES: usize = 150;

struct Mesh {
    points: Vec<Vec3>,
    tets: Vec<[u32; 4]>,
    surface: Vec<[u32; 3]>,
}

fn sphere_mesh(center: Vec3) -> Mesh {
    let r = RADIUS;
    let h = SPACING;
    let steps = ((2.0 * r / h).ceil() as usize) + 1;
    let start = -r;
    let mut index: HashMap<(usize, usize, usize), u32> = HashMap::new();
    let mut points = Vec::new();

    let coord = |i: usize| start + i as f64 * h;
    for i in 0..=steps {
        for j in 0..=steps {
            for k in 0..=steps {
                let p = Vec3 {
                    x: center.x + coord(i),
                    y: center.y + coord(j),
                    z: center.z + coord(k),
                };
                let d2 =
                    (p.x - center.x).powi(2) + (p.y - center.y).powi(2) + (p.z - center.z).powi(2);
                if d2 <= r * r {
                    index.insert((i, j, k), points.len() as u32);
                    points.push(p);
                }
            }
        }
    }

    let mut tets = Vec::new();
    for i in 0..steps {
        for j in 0..steps {
            for k in 0..steps {
                let mut corner = [0u32; 8];
                let mut all = true;
                for (n, (di, dj, dk)) in [
                    (0, 0, 0),
                    (1, 0, 0),
                    (1, 1, 0),
                    (0, 1, 0),
                    (0, 0, 1),
                    (1, 0, 1),
                    (1, 1, 1),
                    (0, 1, 1),
                ]
                .into_iter()
                .enumerate()
                {
                    if let Some(&idx) = index.get(&(i + di, j + dj, k + dk)) {
                        corner[n] = idx;
                    } else {
                        all = false;
                        break;
                    }
                }
                if !all {
                    continue;
                }
                // Six-tetrahedron decomposition around the 0-6 diagonal.
                for t in [
                    [0, 1, 2, 6],
                    [0, 2, 3, 6],
                    [0, 3, 7, 6],
                    [0, 7, 4, 6],
                    [0, 4, 5, 6],
                    [0, 5, 1, 6],
                ] {
                    tets.push([corner[t[0]], corner[t[1]], corner[t[2]], corner[t[3]]]);
                }
            }
        }
    }

    // Boundary faces = faces occurring exactly once across all tets.
    let mut faces: HashMap<(u32, u32, u32), (usize, [u32; 3])> = HashMap::new();
    for t in &tets {
        for (a, b, c) in [
            (t[0], t[2], t[1]),
            (t[0], t[1], t[3]),
            (t[1], t[2], t[3]),
            (t[0], t[3], t[2]),
        ] {
            let mut key = [a, b, c];
            key.sort_unstable();
            faces
                .entry((key[0], key[1], key[2]))
                .and_modify(|e| e.0 += 1)
                .or_insert((1, [a, b, c]));
        }
    }
    let mut surface = Vec::new();
    let mut boundary_vertices = HashSet::new();
    for (_, (count, tri)) in faces {
        if count != 1 {
            continue;
        }
        let centroid = Vec3 {
            x: (points[tri[0] as usize].x + points[tri[1] as usize].x + points[tri[2] as usize].x)
                / 3.0,
            y: (points[tri[0] as usize].y + points[tri[1] as usize].y + points[tri[2] as usize].y)
                / 3.0,
            z: (points[tri[0] as usize].z + points[tri[1] as usize].z + points[tri[2] as usize].z)
                / 3.0,
        };
        let p0 = points[tri[0] as usize];
        let p1 = points[tri[1] as usize];
        let p2 = points[tri[2] as usize];
        let e1 = (p1.x - p0.x, p1.y - p0.y, p1.z - p0.z);
        let e2 = (p2.x - p0.x, p2.y - p0.y, p2.z - p0.z);
        let n = (
            e1.1 * e2.2 - e1.2 * e2.1,
            e1.2 * e2.0 - e1.0 * e2.2,
            e1.0 * e2.1 - e1.1 * e2.0,
        );
        let outward = (
            centroid.x - center.x,
            centroid.y - center.y,
            centroid.z - center.z,
        );
        let dot = n.0 * outward.0 + n.1 * outward.1 + n.2 * outward.2;
        if dot >= 0.0 {
            surface.push(tri);
        } else {
            surface.push([tri[0], tri[2], tri[1]]);
        }
        boundary_vertices.insert(tri[0]);
        boundary_vertices.insert(tri[1]);
        boundary_vertices.insert(tri[2]);
    }

    // Snap boundary vertices onto the ideal sphere so the filled surface is a
    // faceted sphere instead of a stair-stepped voxel boundary.
    for idx in boundary_vertices {
        let p = points[idx as usize];
        let dx = p.x - center.x;
        let dy = p.y - center.y;
        let dz = p.z - center.z;
        let len = (dx * dx + dy * dy + dz * dz).sqrt();
        if len > 1e-12 {
            let s = r / len;
            points[idx as usize] = Vec3 {
                x: center.x + dx * s,
                y: center.y + dy * s,
                z: center.z + dz * s,
            };
        }
    }

    Mesh {
        points,
        tets,
        surface,
    }
}

fn main() -> std::io::Result<()> {
    std::fs::create_dir_all("target/merge")?;
    let out_path = std::env::var("SOLID_CSV")
        .unwrap_or_else(|_| "target/merge/solid_ball_frames.csv".to_string());
    let tear = std::env::var("SOLID_TEAR")
        .ok()
        .and_then(|s| s.parse::<f64>().ok())
        .unwrap_or(0.04);
    let mut out = BufWriter::new(File::create(&out_path)?);
    let world = world_create(Vec3::default());
    assert!(!world.is_null());

    let mesh_a = sphere_mesh(Vec3 {
        x: -3.0,
        y: 0.0,
        z: 0.0,
    });
    let mesh_b = sphere_mesh(Vec3 {
        x: 3.0,
        y: 0.0,
        z: 0.0,
    });
    println!(
        "mesh points={} tets={} surface_tris={}",
        mesh_a.points.len(),
        mesh_a.tets.len(),
        mesh_a.surface.len()
    );

    let mut ids = [0u32; 2];
    let mut all_tets: Vec<(u8, Vec<[u32; 4]>)> = Vec::new();
    for (n, mesh) in [mesh_a, mesh_b].into_iter().enumerate() {
        all_tets.push((n as u8, mesh.tets.clone()));
        let tet_flat: Vec<u32> = mesh.tets.iter().flat_map(|t| t.iter().copied()).collect();
        let id = soft_body_build_tetra_mesh(
            world,
            Vec3::default(),
            mesh.points.as_ptr(),
            mesh.points.len() as u32,
            tet_flat.as_ptr(),
            mesh.tets.len() as u32,
            0.01,
            2.0e-3,
            8,
        );
        assert_ne!(id, u32::MAX);
        for tri in &mesh.surface {
            assert_eq!(
                soft_body_add_triangle(world, id, tri[0], tri[1], tri[2]),
                Bool::TRUE
            );
        }
        ids[n] = id;
    }
    let [a, b] = ids;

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

    for (id, vx) in [(a, 6.0), (b, -6.0)] {
        for i in 0..soft_body_particle_count(world, id) {
            assert_eq!(
                soft_body_set_particle_velocity(world, id, i, vx, 0.0, 0.0),
                Bool::TRUE
            );
        }
    }

    for (body, tets) in &all_tets {
        for (i, t) in tets.iter().enumerate() {
            writeln!(out, "X,0,{body},{i},{},{},{},{}", t[0], t[1], t[2], t[3])?;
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

            let tris = soft_body_read_triangles(world, id, std::ptr::null_mut(), 0) as usize;
            let mut tri_buf = vec![0u32; tris * 3];
            let read_tris =
                soft_body_read_triangles(world, id, tri_buf.as_mut_ptr(), (tris * 3) as u32);
            assert_eq!(read_tris as usize, tris);
            for t in tri_buf.as_chunks::<3>().0 {
                writeln!(out, "T,{frame},{body},{},{},{}", t[0], t[1], t[2])?;
            }
            let edge_count = soft_body_read_edges(world, id, std::ptr::null_mut(), 0) as usize;
            let mut edge_buf = vec![0u32; edge_count * 2];
            let read_edges =
                soft_body_read_edges(world, id, edge_buf.as_mut_ptr(), (edge_count * 2) as u32);
            assert_eq!(read_edges as usize, edge_count);
            for e in edge_buf.as_chunks::<2>().0 {
                writeln!(out, "E,{frame},{body},{},{}", e[0], e[1])?;
            }
        }
    }

    out.flush()?;
    world_destroy(world);
    println!("wrote {out_path} (tear={tear})");
    Ok(())
}
