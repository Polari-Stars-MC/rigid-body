//! Contract test for `mps-cann/src/binary.rs`, the CANN kernel inventory and
//! the lookup order (environment directory first, embedded images second).

use super::code_only;

const BINARY_SOURCE: &str = include_str!("../../../mps-cann/src/binary.rs");

/// The seven entry points every native backend must publish, paired with their
/// Rust constant names.
const ENTRY_POINTS: [(&str, &str); 7] = [
    ("FLUID_GATHER", "mps_fluid_gather"),
    ("FLUID_DENSITY", "mps_fluid_density"),
    ("FLUID_FORCE", "mps_fluid_force"),
    ("SOFT_MEASURE_EDGES", "mps_soft_measure_edges"),
    ("SOFT_PROJECT_PARTICLES", "mps_soft_project_particles"),
    ("RIGID_SOLVE_POINTS", "mps_rigid_solve_points"),
    ("RIGID_SCATTER_BODIES", "mps_rigid_scatter_bodies"),
];

#[test]
fn the_cann_kernel_inventory_is_the_seven_published_entry_points() {
    let source = code_only(BINARY_SOURCE);
    for (constant, entry) in ENTRY_POINTS {
        let marker = format!("pub const {constant}: &str = \"{entry}\";");
        assert!(
            source.contains(&marker),
            "the CANN kernel table no longer names {entry}"
        );
    }
    let start = source
        .find("pub const KERNELS: [&str; 7] = [")
        .expect("the CANN KERNELS table is missing");
    let rest = &source[start..];
    let end = rest.find("];").expect("the CANN KERNELS table is unclosed");
    let table = &rest[..end];
    for (constant, _) in ENTRY_POINTS {
        let marker = format!("    {constant},\n");
        assert!(
            table.contains(&marker),
            "the CANN KERNELS table no longer lists {constant}"
        );
    }
}

#[test]
fn the_cann_kernel_lookup_uses_the_environment_directory_then_embedded_images() {
    let source = code_only(BINARY_SOURCE);
    assert!(
        source.contains("const SUFFIXES: [&str; 2] = [\".o\", \".bin\"];"),
        "the CANN precompiled kernel suffixes changed"
    );
    assert!(
        source.contains("const KERNEL_DIRECTORY: &str = \"MPS_CANN_KERNEL\";"),
        "the CANN kernel directory environment variable changed"
    );
    assert!(
        source.contains("MPS_CANN_KERNEL or build with the CANN toolkit"),
        "the missing-kernel remedy must name the environment variable"
    );
    assert!(
        source.contains("static TABLE: [(&str, &[u8]); KERNELS.len()]"),
        "the embedded kernel image table no longer follows KERNELS"
    );
}
