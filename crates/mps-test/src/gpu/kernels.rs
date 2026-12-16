//! Cross-backend contract test for the CUDA and OpenCL kernel sources and the
//! CANN kernel inventory: all three native backends must publish the same seven
//! entry points, with the same stage split.

use super::code_only;

const CUDA_KERNELS: &str = include_str!("../../../mps-cuda/src/kernels.rs");
const OPENCL_KERNELS: &str = include_str!("../../../mps-opencl/src/kernels.rs");
const CANN_BINARY: &str = include_str!("../../../mps-cann/src/binary.rs");

const ENTRY_POINTS: [(&str, &str); 7] = [
    ("FLUID_GATHER", "mps_fluid_gather"),
    ("FLUID_DENSITY", "mps_fluid_density"),
    ("FLUID_FORCE", "mps_fluid_force"),
    ("SOFT_MEASURE_EDGES", "mps_soft_measure_edges"),
    ("SOFT_PROJECT_PARTICLES", "mps_soft_project_particles"),
    ("RIGID_SOLVE_POINTS", "mps_rigid_solve_points"),
    ("RIGID_SCATTER_BODIES", "mps_rigid_scatter_bodies"),
];

fn published_entry(source: &str, backend: &str, constant: &str) -> String {
    let marker = format!("pub const {constant}: &str = \"");
    let start = source
        .find(&marker)
        .unwrap_or_else(|| panic!("{backend} no longer declares `{constant}`"))
        + marker.len();
    let rest = &source[start..];
    let end = rest
        .find('"')
        .unwrap_or_else(|| panic!("{backend} has an unterminated `{constant}`"));
    rest[..end].to_string()
}

#[test]
fn every_native_backend_publishes_the_same_seven_entry_points() {
    let cuda = code_only(CUDA_KERNELS);
    let opencl = code_only(OPENCL_KERNELS);
    let cann = code_only(CANN_BINARY);
    for (constant, entry) in ENTRY_POINTS {
        for (backend, source) in [
            ("mps-cuda", cuda.as_str()),
            ("mps-opencl", opencl.as_str()),
            ("mps-cann", cann.as_str()),
        ] {
            assert_eq!(
                published_entry(source, backend, constant),
                entry,
                "{backend} publishes a different name for {constant}"
            );
        }
        assert!(
            cuda.contains(&format!("extern \"C\" __global__ void {entry}(")),
            "the CUDA source no longer defines {entry}"
        );
        assert!(
            opencl.contains(&format!("__kernel void {entry}(")),
            "the OpenCL source no longer defines {entry}"
        );
    }
}

#[test]
fn each_compiled_backend_builds_three_sources_from_the_same_stage_split() {
    let cuda = code_only(CUDA_KERNELS);
    let opencl = code_only(OPENCL_KERNELS);
    for (backend, source) in [("mps-cuda", cuda.as_str()), ("mps-opencl", opencl.as_str())] {
        for marker in [
            "pub fn fluid_source() -> String",
            "pub fn soft_source() -> String",
            "pub fn rigid_source() -> String",
            "pub const FLUID_NAME: &str = \"mps-fluid\";",
            "pub const SOFT_NAME: &str = \"mps-soft\";",
            "pub const RIGID_NAME: &str = \"mps-rigid\";",
        ] {
            assert!(
                source.contains(marker),
                "{backend} kernels.rs no longer states `{marker}`"
            );
        }
    }
}
