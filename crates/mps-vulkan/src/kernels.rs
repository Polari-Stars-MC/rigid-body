//! The compute kernels, kept as WGSL source and compiled to SPIR-V in process.
//!
//! # Why the source is here and not in a `.wgsl` file
//!
//! The workspace's file rules allow Rust, C, C++, Java, Kotlin, Markdown and TOML
//! only, so a shader is a string literal exactly like the OpenCL C the old backend
//! carried. The alternative - a `.glsl` plus a build script - would add a shader
//! toolchain to every build machine for a file that is never edited on its own.
//!
//! # Why WGSL
//!
//! The kernels are the ones the previous backend shipped, retyped to `f64` and
//! kept operation for operation: same accumulation order, same canonical bucket
//! sort, same coincident-pair axis. WGSL is the narrowest way to say that, and
//! `naga` turns it into SPIR-V without a C++ compiler.
//!
//! # Determinism
//!
//! No atomics (each particle owns the slot range the host reserved), one
//! particle per invocation, and a bucket sorted ascending by neighbour slot, so
//! every accumulation happens in the CPU reference's order. Bit-exactness with
//! the CPU path is still not claimed: a driver may contract `a * b + c` into an
//! FMA. The parity tests compare within a relative tolerance.

/// The gather pass: reserve and fill one neighbour bucket per particle.
///
/// Bindings: `params` uniform, `pos_mass`, `cells`, `offsets`, `neighbors`,
/// `cell_starts`, `bucket_len`.
pub const FLUID_GATHER: &str = r#"
struct Params {
    h: f64,
    h2: f64,
    poly6_k: f64,
    spiky_k: f64,
    visc_k: f64,
    gas_constant: f64,
    rest_density: f64,
    count: u32,
    pad0: u32,
    coincident_epsilon: f64,
    pad1: u32,
    pad2: u32,
};

@group(0) @binding(0) var<uniform> params: Params;
@group(0) @binding(1) var<storage, read> pos_mass: array<vec4<f64>>;
@group(0) @binding(2) var<storage, read> cells: array<u32>;
@group(0) @binding(3) var<storage, read> offsets: array<u32>;
@group(0) @binding(4) var<storage, read_write> neighbors: array<u32>;
@group(0) @binding(5) var<storage, read> cell_starts: array<u32>;
@group(0) @binding(6) var<storage, read_write> bucket_len: array<u32>;

const NEIGHBOR_CELLS: u32 = 27u;

@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
    let i = gid.x;
    if (i >= params.count) {
        return;
    }
    let pi = pos_mass[i].xyz;
    let base = i * (NEIGHBOR_CELLS + 1u);
    // The reservation `offsets[i + 1] - offsets[i]` is the exact number of slots
    // the host counted for this particle, and `neighbors` holds exactly
    // `offsets[count]` words. A write past the reservation would either land in
    // the slots of the next particle - every lane owns an adjacent range, so that
    // is a race - or run past the end of the buffer when `i` is the last
    // particle. A surplus entry is therefore dropped and `bucket_len` stays the
    // number of entries the read passes see.
    let begin = offsets[i];
    let capacity = offsets[i + 1u] - begin;
    var n: u32 = 0u;
    for (var c: u32 = 0u; c < NEIGHBOR_CELLS; c = c + 1u) {
        let slot = cells[base + c];
        if (slot == 0xFFFFFFFFu) {
            continue;
        }
        let start = cell_starts[slot];
        let end = cell_starts[slot + 1u];
        for (var j: u32 = start; j < end; j = j + 1u) {
            if (j == i) {
                continue;
            }
            let d = pi - pos_mass[j].xyz;
            let d2 = dot(d, d);
            if (d2 < params.h2) {
                if (n >= capacity) {
                    continue;
                }
                neighbors[begin + n] = j;
                n = n + 1u;
            }
        }
    }
    // Canonical order: ascending neighbour slot, like the CPU CSR buckets.
    for (var a: u32 = 1u; a < n; a = a + 1u) {
        let value = neighbors[begin + a];
        var b = a;
        loop {
            if (b == 0u) { break; }
            if (neighbors[begin + b - 1u] <= value) { break; }
            neighbors[begin + b] = neighbors[begin + b - 1u];
            b = b - 1u;
        }
        neighbors[begin + b] = value;
    }
    bucket_len[i] = n;
}
"#;

/// The density pass: `rho` and `pressure`, in place.
///
/// Bindings: `params`, `pos_mass`, `offsets`, `neighbors`, `rho_pres`,
/// `bucket_len`.
pub const FLUID_DENSITY: &str = r#"
struct Params {
    h: f64,
    h2: f64,
    poly6_k: f64,
    spiky_k: f64,
    visc_k: f64,
    gas_constant: f64,
    rest_density: f64,
    count: u32,
    pad0: u32,
    coincident_epsilon: f64,
    pad1: u32,
    pad2: u32,
};

@group(0) @binding(0) var<uniform> params: Params;
@group(0) @binding(1) var<storage, read> pos_mass: array<vec4<f64>>;
@group(0) @binding(2) var<storage, read> offsets: array<u32>;
@group(0) @binding(3) var<storage, read> neighbors: array<u32>;
@group(0) @binding(4) var<storage, read_write> rho_pres: array<vec4<f64>>;
@group(0) @binding(5) var<storage, read> bucket_len: array<u32>;

@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
    let i = gid.x;
    if (i >= params.count) {
        return;
    }
    let pi = pos_mass[i].xyz;
    let mi = pos_mass[i].w;
    // Self term `W(0) * m_i`, with `W(0) = poly6_k * h^6`.
    var rho = params.poly6_k * params.h2 * params.h2 * params.h2 * mi;
    let begin = offsets[i];
    let end = begin + bucket_len[i];
    for (var k: u32 = begin; k < end; k = k + 1u) {
        let j = neighbors[k];
        let d = pi - pos_mass[j].xyz;
        let d2 = dot(d, d);
        if (d2 < params.h2) {
            let diff = params.h2 - d2;
            rho = rho + pos_mass[j].w * (params.poly6_k * diff * diff * diff);
        }
    }
    if (rho < 1e-9) { rho = 1e-9; }
    let pressure = max(params.gas_constant * (rho - params.rest_density), 0.0);
    rho_pres[i] = vec4<f64>(rho, pressure, 0.0, 0.0);
}
"#;

/// The force pass: pressure, viscosity and centroid accumulators.
///
/// Bindings: `params`, `pos_mass`, `vel`, `rho_pres`, `offsets`, `neighbors`,
/// `bucket_len`, `out`.
pub const FLUID_FORCE: &str = r#"
struct Params {
    h: f64,
    h2: f64,
    poly6_k: f64,
    spiky_k: f64,
    visc_k: f64,
    gas_constant: f64,
    rest_density: f64,
    count: u32,
    pad0: u32,
    coincident_epsilon: f64,
    pad1: u32,
    pad2: u32,
};

@group(0) @binding(0) var<uniform> params: Params;
@group(0) @binding(1) var<storage, read> pos_mass: array<vec4<f64>>;
@group(0) @binding(2) var<storage, read> vel: array<vec4<f64>>;
@group(0) @binding(3) var<storage, read> rho_pres: array<vec4<f64>>;
@group(0) @binding(4) var<storage, read> offsets: array<u32>;
@group(0) @binding(5) var<storage, read> neighbors: array<u32>;
@group(0) @binding(6) var<storage, read> bucket_len: array<u32>;
@group(0) @binding(7) var<storage, read_write> out: array<vec4<f64>>;

// The deterministic separation axis of a coincident pair, mirroring the CPU
// `SphKernels::axis`: `(i + j) % 3` selects the axis and the sign is negative.
fn coincident_axis(i: u32, j: u32) -> vec3<f64> {
    let selector = (i + j) % 3u;
    if (selector == 0u) { return vec3<f64>(-1.0, 0.0, 0.0); }
    if (selector == 1u) { return vec3<f64>(0.0, -1.0, 0.0); }
    return vec3<f64>(0.0, 0.0, -1.0);
}

@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
    let i = gid.x;
    if (i >= params.count) {
        return;
    }
    let pi = pos_mass[i].xyz;
    let vi = vel[i].xyz;
    let rho_i = rho_pres[i].x;
    let p_i = rho_pres[i].y;
    let p_over_rho_i2 = p_i / (rho_i * rho_i);

    var pressure = vec3<f64>(0.0);
    var viscosity = vec3<f64>(0.0);
    var centroid = vec3<f64>(0.0);
    var count: f64 = 0.0;

    let begin = offsets[i];
    let end = begin + bucket_len[i];
    for (var k: u32 = begin; k < end; k = k + 1u) {
        let j = neighbors[k];
        let pj = pos_mass[j].xyz;
        let rij = pi - pj;
        let d2 = dot(rij, rij);
        if (d2 >= params.h2) {
            continue;
        }
        let mj = pos_mass[j].w;
        let rho_j = rho_pres[j].x;
        let p_j = rho_pres[j].y;
        let p_over_rho_j2 = p_j / (rho_j * rho_j);

        // Spiky gradient, pointing from j to i.
        var grad = vec3<f64>(0.0);
        if (d2 <= params.coincident_epsilon) {
            grad = coincident_axis(i, j) * (params.spiky_k * (params.h - 1e-9) * (params.h - 1e-9));
        } else {
            let d = sqrt(d2);
            let diff = params.h - d;
            grad = rij * (-params.spiky_k * diff * diff / d);
        }
        pressure = pressure + grad * (mj * (p_over_rho_i2 + p_over_rho_j2));

        // Viscosity Laplacian `45/(pi h^6) (h - d)`, same grouping as the CPU.
        let lap = (params.h - sqrt(d2)) * params.visc_k;
        viscosity = viscosity + (mj * (vel[j].xyz - vi)) / rho_j * lap;

        centroid = centroid + pj;
        count = count + 1.0;
    }

    let base = i * 3u;
    out[base] = vec4<f64>(pressure, count);
    out[base + 1u] = vec4<f64>(viscosity, 0.0);
    out[base + 2u] = vec4<f64>(centroid, 0.0);
}
"#;

/// The soft-body strain limiter, two entry points dispatched alternately.
///
/// Bindings: `params`, `positions`, `inv_mass`, `edge_ends`, `edge_rest`,
/// `inc_starts`, `inc_edges`, `edge_dir`, `edge_excess`.
pub const SOFT: &str = r#"
struct Params {
    edge_count: u32,
    particle_count: u32,
    omega: f64,
    limit: f64,
};

@group(0) @binding(0) var<uniform> params: Params;
@group(0) @binding(1) var<storage, read_write> positions: array<vec4<f64>>;
@group(0) @binding(2) var<storage, read> inv_mass: array<f64>;
@group(0) @binding(3) var<storage, read> edge_ends: array<vec2<u32>>;
@group(0) @binding(4) var<storage, read> edge_rest: array<f64>;
@group(0) @binding(5) var<storage, read> inc_starts: array<u32>;
@group(0) @binding(6) var<storage, read> inc_edges: array<u32>;
@group(0) @binding(7) var<storage, read_write> edge_dir: array<vec4<f64>>;
@group(0) @binding(8) var<storage, read_write> edge_excess: array<f64>;

// One edge per invocation: the direction `a -> b` and, when the edge is stretched
// past the limit, how much of it has to be folded back. Everything is read from
// the frozen position snapshot, which is what makes the sweep order-independent.
@compute @workgroup_size(64)
fn measure_edges(@builtin(global_invocation_id) id: vec3<u32>) {
    let e = id.x;
    if (e >= params.edge_count) {
        return;
    }
    let ends = edge_ends[e];
    let d = positions[ends.y].xyz - positions[ends.x].xyz;
    let len = length(d);
    let rest = max(edge_rest[e], 1.0e-9);
    var dir = vec3<f64>(0.0, 0.0, 0.0);
    // The annotation matters: without it WGSL infers `f32` from `0.0`, and the
    // `f64` excess below cannot be assigned to it.
    var excess: f64 = 0.0;
    if (len > 1.0e-9) {
        dir = d / len;
        // `strain = len / rest - 1`; the excess is measured against
        // `rest * (1 + limit)`, so a compressed or tension-only edge produces
        // none.
        let strain = len / rest - 1.0;
        if (strain > params.limit) {
            excess = len - rest - rest * params.limit;
        }
    }
    edge_dir[e] = vec4<f64>(dir, 0.0);
    edge_excess[e] = excess;
}

// One particle per invocation: reduce its incident edges in ascending edge order
// and take one under-relaxed step.
@compute @workgroup_size(64)
fn project_particles(@builtin(global_invocation_id) id: vec3<u32>) {
    let i = id.x;
    if (i >= params.particle_count) {
        return;
    }
    let im = inv_mass[i];
    if (im <= 0.0) {
        return;
    }
    let first = inc_starts[i];
    let last = inc_starts[i + 1u];
    if (last <= first) {
        return;
    }
    var delta = vec3<f64>(0.0, 0.0, 0.0);
    for (var k = first; k < last; k = k + 1u) {
        let e = inc_edges[k];
        let excess = edge_excess[e];
        if (excess <= 0.0) {
            continue;
        }
        let ends = edge_ends[e];
        let ima = inv_mass[ends.x];
        let imb = inv_mass[ends.y];
        let total = ima + imb;
        if (total <= 0.0) {
            continue;
        }
        let share = excess / total;
        let dir = edge_dir[e].xyz;
        if (ends.x == i) {
            delta += dir * (share * ima);
        } else {
            delta -= dir * (share * imb);
        }
    }
    let degree = f64(last - first);
    delta = delta * (params.omega / degree);
    positions[i] = vec4<f64>(positions[i].xyz + delta, 0.0);
}
"#;

/// Compile one WGSL module to SPIR-V words.
///
/// Every entry point of the module is emitted; a pipeline picks one by name.
/// A shader that fails to parse or validate is a programming error, so the error
/// text is returned to the caller, which turns it into a status and a message the
/// host prints instead of a panic that would cross the C ABI.
pub fn compile(source: &str) -> Result<Vec<u32>, String> {
    let module = naga::front::wgsl::parse_str(source)
        .map_err(|error| format!("wgsl: {}", error.emit_to_string(source)))?;
    let mut validator = naga::valid::Validator::new(
        naga::valid::ValidationFlags::all(),
        naga::valid::Capabilities::all(),
    );
    let info = validator
        .validate(&module)
        .map_err(|error| format!("wgsl validation: {error:?}"))?;
    let options = naga::back::spv::Options::default();
    naga::back::spv::write_vec(&module, &info, &options, None)
        .map_err(|error| format!("spir-v: {error:?}"))
}
