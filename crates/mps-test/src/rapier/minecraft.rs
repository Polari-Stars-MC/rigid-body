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
}
