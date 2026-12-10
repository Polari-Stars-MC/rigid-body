//! Test mirror for `mps_core::rapier::minecraft` (mirrors `crates/mps-core/src/rapier/minecraft.rs`).

#[cfg(test)]
mod tests {
    use mps_core::rapier::minecraft::{BlockMaterial, MAGIC, MaterialTable, read_header};

    #[test]
    fn magic_is_java_snapshot_marker() {
        // "TSNP" as written big-endian by the Java side (0x5453_4E50).
        assert_eq!(MAGIC.to_be_bytes(), *b"TSNP");
    }

    #[test]
    fn header_rejects_bad_magic() {
        let err = read_header(&[0u8; 16]).expect_err("bad magic must be rejected");
        assert!(err.contains("magic"), "unexpected error: {err}");
    }

    #[test]
    fn material_table_maps_by_index() {
        let table = MaterialTable::from_parts(
            vec![BlockMaterial {
                density: 2.5,
                friction: 0.6,
                restitution: 0.1,
            }],
            vec![42],
        );
        let material = table.get(0).expect("material 0");
        assert_eq!(material.density, 2.5);
        assert_eq!(material.friction, 0.6);
        assert!(table.get(1).is_none());
    }

    /// The per-world terrain table is what lets two worlds hold different
    /// materials. This exercises the additively added pair
    /// (`world_set_global_tables` / `world_terrain_collider_builder_create`)
    /// without touching the published global path.
    #[test]
    fn terrain_material_table_is_per_world() {
        use mps_core::rapier::error::{
            ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_OK, last_error_code,
        };
        use mps_core::rapier::ffi::Bool;
        use mps_core::rapier::ffi::types::WorldHandle;
        use mps_core::rapier::minecraft::{
            world_set_global_tables, world_terrain_collider_builder_create,
        };
        use mps_core::rapier::world::{world_create, world_destroy};

        // One material (density 2.5, friction 0.6, restitution 0.1) and a one-entry
        // palette: `+0 i32 count`, `+4 i32 palette len`, `+8 24 bytes`, `+32 4 bytes`.
        let mut blob = Vec::new();
        blob.extend_from_slice(&1i32.to_le_bytes());
        blob.extend_from_slice(&1i32.to_le_bytes());
        for value in [2.5f64, 0.6, 0.1] {
            blob.extend_from_slice(&value.to_le_bytes());
        }
        blob.extend_from_slice(&0i32.to_le_bytes());

        let setup = || {
            world_create(mps_core::rapier::ffi::Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            })
        };
        let a: *mut WorldHandle = setup();
        let b: *mut WorldHandle = setup();
        assert!(!a.is_null() && !b.is_null());

        assert_eq!(
            world_set_global_tables(a, blob.as_ptr()),
            Bool::TRUE,
            "world A accepts the table"
        );
        assert_eq!(last_error_code(), ERR_OK);

        // B never received a table, so it must refuse rather than fall back to A's.
        let snapshot = [0u8; 16];
        let from_b = world_terrain_collider_builder_create(b, snapshot.as_ptr(), snapshot.len());
        assert!(from_b.is_null(), "world B has no table of its own");
        assert_eq!(last_error_code(), ERR_NOT_FOUND);

        // A does have one, so it gets past the table check and fails on the
        // invalid snapshot instead - which proves A's table is reachable and that
        // the two worlds hold separate state.
        let from_a = world_terrain_collider_builder_create(a, snapshot.as_ptr(), snapshot.len());
        assert!(from_a.is_null());
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        world_destroy(a);
        world_destroy(b);
    }

    /// One 16x16x16 section whose palette holds two block states. `solid` lists
    /// `(x, z, y, palette index)` cells; every other cell is air (palette 0).
    /// bits = 2 packs 32 indices into each big-endian long.
    fn two_block_snapshot(solid: &[(u8, u8, u8, i32)]) -> (Vec<u8>, MaterialTable) {
        let mut cells = [0i32; 4096];
        for &(x, z, y, palette) in solid {
            cells[(x as usize) + (z as usize) * 16 + (y as usize) * 256] = palette;
        }

        let mut words = [0u64; 128];
        for (cell, palette) in cells.iter().copied().enumerate() {
            let long_index = cell / 32;
            let offset = (cell % 32) * 2;
            words[long_index] |= (palette as u64) << offset;
        }

        let mut data = Vec::new();
        data.extend_from_slice(&MAGIC.to_le_bytes());
        data.extend_from_slice(&1i32.to_le_bytes()); // section count
        data.extend_from_slice(&0i32.to_le_bytes()); // min section y
        data.extend_from_slice(&0i32.to_le_bytes()); // no incomplete blocks
        data.push(2u8); // bits per index
        write_varint(&mut data, 3); // air, stone, deepslate
        write_varint(&mut data, 0);
        write_varint(&mut data, 1);
        write_varint(&mut data, 2);
        write_varint(&mut data, 128);
        for word in words {
            data.extend_from_slice(&word.to_be_bytes());
        }

        let table = MaterialTable::from_parts(
            vec![
                BlockMaterial {
                    density: 2.0,
                    friction: 0.6,
                    restitution: 0.1,
                },
                BlockMaterial {
                    density: 4.0,
                    friction: 0.6,
                    restitution: 0.1,
                },
            ],
            vec![-1, 0, 1],
        );
        (data, table)
    }

    fn write_varint(out: &mut Vec<u8>, mut value: i32) {
        loop {
            let mut byte = (value & 0x7F) as u8;
            value >>= 7;
            if value != 0 {
                byte |= 0x80;
            }
            out.push(byte);
            if value == 0 {
                break;
            }
        }
    }

    /// Two full blocks that share friction and restitution merge into one collider.
    /// Its density is the volume-weighted mean, and the merge stays one shape.
    #[test]
    fn merged_blocks_use_volume_weighted_density() {
        use mps_core::rapier::minecraft::build_terrain_colliders_with;

        let (data, table) = two_block_snapshot(&[(0, 0, 0, 1), (1, 0, 0, 2)]);
        let colliders = build_terrain_colliders_with(&data, Some(table)).expect("two solid blocks");
        assert_eq!(
            colliders.len(),
            1,
            "same friction and restitution stay one merge"
        );

        let collider = colliders
            .into_iter()
            .next()
            .expect("the merged collider")
            .build();
        let density = collider.density();
        assert!(
            (density - 3.0).abs() < 1.0e-9,
            "volume-weighted mean of 2 and 4 is 3, got {density}"
        );
        let mass = collider.mass();
        assert!(
            (mass - 6.0).abs() < 1.0e-9,
            "two cubic metres at density 3 weigh 6, got {mass}"
        );
    }

    /// A density of 0 contributes neither mass nor volume, so a merged collider that
    /// has no positive density keeps the builder default and is not given `density(0)`.
    #[test]
    fn zero_density_keeps_the_builder_default() {
        use mps_core::rapier::minecraft::build_terrain_colliders_with;

        let (data, _) = two_block_snapshot(&[(0, 0, 0, 1), (1, 0, 0, 2)]);
        let table = MaterialTable::from_parts(
            vec![
                BlockMaterial {
                    density: 0.0,
                    friction: 0.6,
                    restitution: 0.1,
                },
                BlockMaterial {
                    density: 0.0,
                    friction: 0.6,
                    restitution: 0.1,
                },
            ],
            vec![-1, 0, 1],
        );
        let colliders = build_terrain_colliders_with(&data, Some(table)).expect("two solid blocks");
        assert_eq!(colliders.len(), 1, "zero density must not split the merge");

        let collider = colliders
            .into_iter()
            .next()
            .expect("the merged collider")
            .build();
        let density = collider.density();
        assert!(
            (density - 1.0).abs() < 1.0e-9,
            "no positive density leaves the builder default of 1, got {density}"
        );
    }
}
