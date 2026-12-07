//! The WGSL kernels of the soft-body strain limiter.
//!
//! Two entry points, dispatched alternately `iterations` times: `measure_edges`
//! measures every edge from the frozen position snapshot (Jacobi, so the order does
//! not matter), and `project_particles` reduces each particle's incident edges in
//! incidence order and moves it. The incidence order is fixed by the host packing,
//! so the float sum order - and therefore the result - is deterministic.
//!
//! Layout (all `f32`: WebGPU has no `f64`):
//!
//! * `positions`: one `vec4` per particle, `[x, y, z, 0]`, read-write.
//! * `inv_mass`: one `f32` per particle.
//! * `edge_ends`: one `vec2<u32>` per edge, the two particle slots.
//! * `edge_rest`: one `f32` per edge, the rest length.
//! * `incidence_starts` / `incidence_edges`: the CSR list of incident edges per
//!   particle, ascending by edge index.
//! * `edge_dir` / `edge_excess`: device scratch, one `vec4` / one `f32` per edge.

pub(crate) const SOURCE: &str = r#"
struct Params {
    edge_count: u32,
    particle_count: u32,
    omega_bits: u32,
    limit_bits: u32,
};

@group(0) @binding(0) var<uniform> params: Params;
@group(0) @binding(1) var<storage, read_write> positions: array<vec4<f32>>;
@group(0) @binding(2) var<storage, read> inv_mass: array<f32>;
@group(0) @binding(3) var<storage, read> edge_ends: array<vec2<u32>>;
@group(0) @binding(4) var<storage, read> edge_rest: array<f32>;
@group(0) @binding(5) var<storage, read> inc_starts: array<u32>;
@group(0) @binding(6) var<storage, read> inc_edges: array<u32>;
@group(0) @binding(7) var<storage, read_write> edge_dir: array<vec4<f32>>;
@group(0) @binding(8) var<storage, read_write> edge_excess: array<f32>;

fn omega() -> f32 {
    return bitcast<f32>(params.omega_bits);
}

fn limit() -> f32 {
    return bitcast<f32>(params.limit_bits);
}

// One edge per invocation: the direction `a -> b` and, when the edge is stretched
// past the limit, how much of it has to be folded back. Everything is read from the
// frozen position snapshot, which is what makes the sweep order-independent.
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
    var dir = vec3<f32>(0.0, 0.0, 0.0);
    var excess = 0.0;
    if (len > 1.0e-9) {
        dir = d / len;
        // `strain = len / rest - 1`; the excess is measured against `rest * (1 + limit)`,
        // so a compressed or a tension-only edge produces none.
        let strain = len / rest - 1.0;
        if (strain > limit()) {
            excess = len - rest - rest * limit();
        }
    }
    edge_dir[e] = vec4<f32>(dir, 0.0);
    edge_excess[e] = excess;
}

// One particle per invocation: reduce its incident edges in ascending edge order
// (the incidence table is built in edge order) and take one under-relaxed step.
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
    var delta = vec3<f32>(0.0, 0.0, 0.0);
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
    let degree = f32(last - first);
    delta = delta * (omega() / degree);
    positions[i] = vec4<f32>(positions[i].xyz + delta, 0.0);
}
"#;
