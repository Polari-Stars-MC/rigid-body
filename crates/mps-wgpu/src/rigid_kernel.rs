//! The WGSL kernels of the rigid-body contact relaxation.
//!
//! Two entry points, one per pass of the Jacobi iteration (they are dispatched
//! alternately, `iterations` times each):
//!
//! * `solve_points` — one invocation per contact point: reads the frozen velocities,
//!   computes the point's impulse delta, clamps the accumulated impulse at zero.
//! * `scatter_bodies` — one invocation per body: walks that body's CSR entry list and
//!   applies the accumulated deltas. The list order is fixed by the host packing, so
//!   the float sum order — and therefore the result — is deterministic.
//!
//! Layout (all `f32`: WebGPU has no `f64`):
//!
//! * `body_data`: 6 × `vec4` per body — `[lin.xyz, 0]`, `[ang.xyz, 0]`,
//!   `[inv_mass.xyz, 0]`, then the three rows of the symmetric world inverse inertia.
//! * `point_geo`: 4 × `vec4` per point — `[normal.xyz, inv_mass]`, `arm_a.xyz`,
//!   `arm_b.xyz`, `[bias, 0, 0, 0]`.
//! * `point_ids`: `vec2<u32>` per point — body slot of A and B (`0` = world).
//! * `point_impulse`: `vec4` per point — `[accumulated, delta, 0, 0]`.

/// Words per body: `[lin.xyz, 0]`, `[ang.xyz, 0]`, `inv_mass.xyz`, then the three
/// rows of the symmetric world inverse inertia.
pub(crate) const BODY_STRIDE: usize = 6;

/// The shader source, shared by both entry points.
pub(crate) const SOURCE: &str = r#"
struct Params {
    n_points: u32,
    n_bodies: u32,
    // Under-relaxation factor, as an f32 bit pattern (see RigidGpuConfig::over_relaxation).
    omega_bits: u32,
    pad0: u32,
};

@group(0) @binding(0) var<uniform> params: Params;
@group(0) @binding(1) var<storage, read_write> body_data: array<vec4<f32>>;
@group(0) @binding(2) var<storage, read> point_geo: array<vec4<f32>>;
@group(0) @binding(3) var<storage, read> point_ids: array<vec2<u32>>;
@group(0) @binding(4) var<storage, read_write> point_impulse: array<vec4<f32>>;
@group(0) @binding(5) var<storage, read> csr_offsets: array<u32>;
@group(0) @binding(6) var<storage, read> csr_entries: array<vec2<u32>>;

const BODY_STRIDE: u32 = 6u;
const POINT_GEO_STRIDE: u32 = 4u;

fn body_linear(slot: u32) -> vec4<f32> {
    return body_data[slot * BODY_STRIDE];
}

fn body_angular(slot: u32) -> vec3<f32> {
    return body_data[slot * BODY_STRIDE + 1u].xyz;
}

/// Per-axis inverse mass (translation locking included).
fn body_inv_mass(slot: u32) -> vec3<f32> {
    return body_data[slot * BODY_STRIDE + 2u].xyz;
}

/// `inv_inertia * v` for the symmetric 3x3 stored in the body's three rows.
fn mul_inv_inertia(slot: u32, v: vec3<f32>) -> vec3<f32> {
    let base = slot * BODY_STRIDE + 3u;
    return vec3<f32>(
        dot(body_data[base].xyz, v),
        dot(body_data[base + 1u].xyz, v),
        dot(body_data[base + 2u].xyz, v),
    );
}

/// Pass A: one impulse delta per contact point, from the frozen velocity snapshot.
@compute @workgroup_size(64)
fn solve_points(@builtin(global_invocation_id) gid: vec3<u32>) {
    let p = gid.x;
    if (p >= params.n_points) {
        return;
    }
    let ids = point_ids[p];
    let normal = point_geo[p * POINT_GEO_STRIDE];
    let arm_a = point_geo[p * POINT_GEO_STRIDE + 1u].xyz;
    let arm_b = point_geo[p * POINT_GEO_STRIDE + 2u].xyz;
    let bias = point_geo[p * POINT_GEO_STRIDE + 3u].x;

    let va = body_linear(ids.x).xyz + cross(body_angular(ids.x), arm_a);
    let vb = body_linear(ids.y).xyz + cross(body_angular(ids.y), arm_b);
    // `vn + bias` is the excess closing speed: zero for a touching point, and
    // `dist / dt`-limited for a speculative one (see the CPU reference).
    let vn = dot(normal.xyz, vb - va) + bias;

    // Drive the excess closing speed to zero. The accumulated impulse is clamped at
    // zero: a contact can push a pair apart but never pull it together, so this cannot
    // add energy. `omega` under-relaxes the step, which is what keeps a Jacobi sweep
    // over a tall stack from overshooting its own contacts.
    let lambda = point_impulse[p].x;
    let next = max(0.0, lambda - bitcast<f32>(params.omega_bits) * normal.w * vn);
    point_impulse[p] = vec4<f32>(next, next - lambda, 0.0, 0.0);
}

/// Pass B: reduce every point's delta onto its bodies, in CSR order.
@compute @workgroup_size(64)
fn scatter_bodies(@builtin(global_invocation_id) gid: vec3<u32>) {
    let b = gid.x;
    if (b >= params.n_bodies) {
        return;
    }
    var linear = body_data[b * BODY_STRIDE];
    var angular = body_angular(b);
    // Per-axis inverse mass: a body with a locked axis does not respond along it.
    let inv_mass = body_inv_mass(b);

    let start = csr_offsets[b];
    let end = csr_offsets[b + 1u];
    for (var e: u32 = start; e < end; e = e + 1u) {
        let entry = csr_entries[e];
        let p = entry.x;
        let side = entry.y;
        let delta = point_impulse[p].y;
        let normal = point_geo[p * POINT_GEO_STRIDE].xyz;
        let impulse = normal * delta;
        // `impulse * inv_mass` in WGSL is component-wise for two vec3s.
        if (side == 1u) {
            let arm = point_geo[p * POINT_GEO_STRIDE + 2u].xyz;
            linear = vec4<f32>(linear.xyz + impulse * inv_mass, 0.0);
            angular = angular + mul_inv_inertia(b, cross(arm, impulse));
        } else {
            let arm = point_geo[p * POINT_GEO_STRIDE + 1u].xyz;
            linear = vec4<f32>(linear.xyz - impulse * inv_mass, 0.0);
            angular = angular - mul_inv_inertia(b, cross(arm, impulse));
        }
    }

    body_data[b * BODY_STRIDE] = linear;
    body_data[b * BODY_STRIDE + 1u] = vec4<f32>(angular, 0.0);
}
"#;
