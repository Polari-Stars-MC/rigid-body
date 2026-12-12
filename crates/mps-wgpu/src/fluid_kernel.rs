//! The WGSL kernels and their bind-group plumbing.
//!
//! The shaders mirror [`super::super::passes`] operation by operation, so the device
//! and the CPU compute the same quantity:
//!
//! ```text
//! gather  : reserve a bucket per particle, walk its 27-cell neighbourhood,
//!           append (j != i, d^2 < h^2), insertion-sort ascending by slot
//! density : rho_i = m_i W(0) + sum_bucket m_j W(d^2), then pressure
//! force   : sum_bucket m_j (p_i/rho_i^2 + p_j/rho_j^2) grad W, viscosity,
//!           centroid
//! ```
//!
//! Three things make the device result *deterministic*, which is unusual for a GPU
//! SPH kernel:
//!
//! * no atomics — each particle owns a fixed slot range reserved by the CPU prefix
//!   sum, so the write target of every lane is known in advance;
//! * a canonical order — the bucket is sorted ascending by neighbour slot, exactly
//!   like the CPU list, so every accumulation happens in the same order;
//! * one particle per invocation for the kernel passes — a neighbour never has two
//!   concurrent writers.
//!
//! Bit-exactness with the CPU path is *not* claimed: a driver may contract `a * b +
//! c` into an FMA. The tests compare the two backends within a relative tolerance
//! instead, and the CPU paths among themselves bit for bit.
//!
//! ## Bindings
//!
//! WebGPU guarantees at least 8 storage buffers per stage; the force pass uses 6 and
//! every other pass fewer, so the backend runs on the ``downlevel'' limit set too.

use bytemuck::{Pod, Zeroable};

/// Per-step constants, one uniform buffer shared by all three passes.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, Pod, Zeroable)]
pub(crate) struct KernelParams {
    /// Smoothing radius `h`.
    pub h: f32,
    /// `h^2`.
    pub h2: f32,
    /// Poly6 normalisation `315 / (64 pi h^9)`.
    pub poly6_k: f32,
    /// Spiky normalisation `45 / (pi h^6)`.
    pub spiky_k: f32,
    /// Viscosity normalisation `45 / (pi h^6)`.
    pub visc_k: f32,
    /// Equation-of-state stiffness.
    pub gas_constant: f32,
    /// Rest density.
    pub rest_density: f32,
    /// Particle count.
    pub count: u32,
    /// `1e-18`, i.e. the "coincident pair" threshold of the CPU kernel.
    pub coincident_epsilon: f32,
    /// Padding to a 16-byte multiple.
    pub pad: [f32; 3],
}

/// Storage arrays of one step, as `vec4`s (the layout the shaders index).
///
/// * `pos_mass` — `(x, y, z, m)` per particle;
/// * `vel` — `(vx, vy, vz, 0)`;
/// * `rho_pres` — `(rho, pressure, 0, 0)`;
/// * `out` — three `vec4` per particle: `(pressure_force, neighbours)`,
///   `(viscosity_force, 0)`, `(centroid, 0)`.
///
/// The bucket of a particle lives in `neighbors[offsets[i] .. offsets[i + 1]]`;
/// `bucket_len[i]` is how many entries the gather actually pushed there. The
/// reservation is also the bound the gather writes within, so the read passes walk
/// the explicit length and never the reservation.
pub(crate) const OUT_STRIDE: usize = 3;

/// The gather pass: reserve + fill one neighbour bucket per particle.
pub(crate) const GATHER_WGSL: &str = r#"
struct Params {
    h: f32,
    h2: f32,
    poly6_k: f32,
    spiky_k: f32,
    visc_k: f32,
    gas_constant: f32,
    rest_density: f32,
    count: u32,
    coincident_epsilon: f32,
    pad0: f32,
    pad1: f32,
    pad2: f32,
};

@group(0) @binding(0) var<uniform> params: Params;
@group(0) @binding(1) var<storage, read> pos_mass: array<vec4<f32>>;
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
    // is a race, not a cosmetic error - or run past the end of the buffer when `i`
    // is the last particle. A surplus entry therefore means the host's cell table
    // and this distance test disagree; it is dropped instead of written, and
    // `bucket_len` stays the number of entries the read passes see.
    let begin = offsets[i];
    let capacity = offsets[i + 1u] - begin;
    var n: u32 = 0u;
    // The CPU pre-expands the 27-cell neighbourhood into `cells`, with
    // `0xFFFFFFFF` marking an out-of-range or empty cell.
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
    // Canonical order: ascending neighbour slot, like the CPU CSR buckets. The
    // bucket is short (the 27-cell neighbourhood of one particle), so an insertion
    // sort is cheaper than any parallel scheme and needs no extra memory.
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
pub(crate) const DENSITY_WGSL: &str = r#"
struct Params {
    h: f32,
    h2: f32,
    poly6_k: f32,
    spiky_k: f32,
    visc_k: f32,
    gas_constant: f32,
    rest_density: f32,
    count: u32,
    coincident_epsilon: f32,
    pad0: f32,
    pad1: f32,
    pad2: f32,
};

@group(0) @binding(0) var<uniform> params: Params;
@group(0) @binding(1) var<storage, read> pos_mass: array<vec4<f32>>;
@group(0) @binding(2) var<storage, read> offsets: array<u32>;
@group(0) @binding(3) var<storage, read> neighbors: array<u32>;
@group(0) @binding(4) var<storage, read_write> rho_pres: array<vec4<f32>>;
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
    rho_pres[i] = vec4<f32>(rho, pressure, 0.0, 0.0);
}
"#;

/// The force pass: pressure, viscosity and centroid accumulators.
pub(crate) const FORCE_WGSL: &str = r#"
struct Params {
    h: f32,
    h2: f32,
    poly6_k: f32,
    spiky_k: f32,
    visc_k: f32,
    gas_constant: f32,
    rest_density: f32,
    count: u32,
    coincident_epsilon: f32,
    pad0: f32,
    pad1: f32,
    pad2: f32,
};

@group(0) @binding(0) var<uniform> params: Params;
@group(0) @binding(1) var<storage, read> pos_mass: array<vec4<f32>>;
@group(0) @binding(2) var<storage, read> vel: array<vec4<f32>>;
@group(0) @binding(3) var<storage, read> rho_pres: array<vec4<f32>>;
@group(0) @binding(4) var<storage, read> offsets: array<u32>;
@group(0) @binding(5) var<storage, read> neighbors: array<u32>;
@group(0) @binding(6) var<storage, read> bucket_len: array<u32>;
@group(0) @binding(7) var<storage, read_write> out: array<vec4<f32>>;

// The deterministic separation axis of a coincident pair, mirroring the CPU
// `SphKernels::axis`: `(i + j) % 3` selects the axis and the sign is negative.
fn coincident_axis(i: u32, j: u32) -> vec3<f32> {
    let selector = (i + j) % 3u;
    if (selector == 0u) { return vec3<f32>(-1.0, 0.0, 0.0); }
    if (selector == 1u) { return vec3<f32>(0.0, -1.0, 0.0); }
    return vec3<f32>(0.0, 0.0, -1.0);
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

    var pressure = vec3<f32>(0.0);
    var viscosity = vec3<f32>(0.0);
    var centroid = vec3<f32>(0.0);
    var count: f32 = 0.0;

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
        var grad = vec3<f32>(0.0);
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
    out[base] = vec4<f32>(pressure, count);
    out[base + 1u] = vec4<f32>(viscosity, 0.0);
    out[base + 2u] = vec4<f32>(centroid, 0.0);
}
"#;
