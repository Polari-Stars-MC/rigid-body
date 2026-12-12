//! The OpenCL C sources of the three stages, embedded as strings.
//!
//! # Why strings
//!
//! The device compiles these at run time, so the kernels live in the binary as
//! string literals instead of `.cl` files: the Rust build never invokes an
//! OpenCL compiler, needs no SDK headers and no build script, and the crate
//! builds on a machine with no OpenCL install at all.
//!
//! # Translation rules
//!
//! The WGSL of `mps-wgpu` is the specification and the CUDA C of `mps-cuda` is
//! the same translation one step away, so these kernels reproduce both operation
//! by operation: same layouts, same argument order, same grouping of every
//! multiply and divide, same accumulation order. What changed is only what the
//! language forced:
//!
//! * OpenCL C has native `float3`/`float4` vectors with `.xyz` swizzles, so the
//!   hand-written three-lane struct and the `make_vec3`/`add_vec3`/`scale_vec3`/
//!   `dot_vec3`/`mul_vec3` helpers the CUDA translation needed collapse into the
//!   operators themselves (`a - b`, `a * s`, `dot(a, b)`, component-wise `a * b`).
//!   Only `cross3`, `pack_row` and the explicit dot of the three-lane part of a
//!   row are written out, because those are not built in.
//! * The workgroup is a flat dimension: `get_global_id(0)` takes the place of
//!   `blockIdx.x * blockDim.x + threadIdx.x`, the host rounds the global size up
//!   to a multiple of `abi::WORKGROUP_SIZE`, and the bounds test the WGSL applies
//!   to `global_invocation_id` is applied to the computed index.
//! * The WGSL uniform block becomes either a by-value `struct` argument (fluid,
//!   whose parameters are the ABI's own 48-byte block) or plain scalar kernel
//!   arguments (soft and rigid, which pass an under-relaxation factor and two
//!   counts). No f32 bit-casting is needed, unlike WGSL: a float is a kernel
//!   argument here.
//! * `max`/`min` are written as comparisons where the reference writes them, so
//!   the kernels depend on no header at all; `sqrt` is the only built-in call,
//!   and it is the correctly rounded square root, the same quantity the WGSL
//!   `sqrt` and the CUDA `sqrtf` compute.
//! * Address spaces are explicit: every buffer argument is `__global`.
//! * The program is built with `-cl-std=CL1.2` and without the fast-math or
//!   `-cl-mad-enable` options, so the compiler neither reassociates a sum nor
//!   contracts `a * b + c` into an FMA on its own initiative.
//!
//! Bit-exactness with the CPU reference is still not claimed for the last reason
//! the CUDA backend does not claim it: a driver may fuse an operation of its own
//! accord. The parity tests compare within a relative tolerance (1e-4 for the
//! fluid stage, 2e-3 for the rigid one).

/// The helpers every translation unit opens with.
///
/// The three-lane helpers only cover what OpenCL C does not provide: the
/// component-wise operators, the row packing and the cross product. Everything
/// else is written with the language's own vector arithmetic, which is what the
/// `Vec3` helper functions of the CUDA translation expand to.
const PRELUDE: &str = r#"
// The three-lane part of a sixteen-byte device row: `float4` is the layout, `xyz`
// is what the arithmetic uses.
static inline float dot3(float3 a, float3 b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static inline float3 cross3(float3 a, float3 b) {
    return (float3)(a.y * b.z - a.z * b.y,
                    a.z * b.x - a.x * b.z,
                    a.x * b.y - a.y * b.x);
}

// One `vec4` device row from a three-lane value and a fourth lane.
static inline float4 pack_row(float3 v, float w) {
    return (float4)(v.x, v.y, v.z, w);
}
"#;

/// The fluid pair stage: `gather`, `density`, `force`.
///
/// One kernel per WGSL pass, enqueued in order on one in-order queue, which is
/// the sequencing a WGSL compute pass gets from its dispatches.
const FLUID: &str = r#"
// The ABI's 48-byte parameter block, field for field: seven floats, the particle
// count, the coincident-pair threshold and three padding words.
typedef struct {
    float h;
    float h2;
    float poly6_k;
    float spiky_k;
    float visc_k;
    float gas_constant;
    float rest_density;
    uint count;
    float coincident_epsilon;
    float pad0;
    float pad1;
    float pad2;
} FluidParams;

#define NEIGHBOR_CELLS 27u
#define EMPTY_SLOT 0xFFFFFFFFu

// Pass 1: reserve and fill one neighbour bucket per work-item.
//
// Each particle owns the slot range `offsets[i] .. offsets[i + 1]` that the host
// reserved, so no atomic is needed: the write target is known before the work-item
// starts. The bucket is then insertion-sorted ascending by neighbour slot, which is
// the canonical order of the CPU reference, so the two read passes accumulate in
// exactly the same order.
__kernel void mps_fluid_gather(
    const FluidParams params,
    __global const float4 *pos_mass,
    __global const uint *cells,
    __global const uint *offsets,
    __global uint *neighbors,
    __global const uint *cell_starts,
    __global uint *bucket_len)
{
    uint i = (uint)get_global_id(0);
    if (i >= params.count) {
        return;
    }
    float3 pi = pos_mass[i].xyz;
    uint base = i * (NEIGHBOR_CELLS + 1u);
    // The reservation `offsets[i + 1] - offsets[i]` is the exact number of slots
    // the host counted for this particle, and `neighbors` holds exactly
    // `offsets[count]` words. A write past the reservation would either land in
    // the slots of the next particle - every work-item owns an adjacent range, so
    // that is a race, not a cosmetic error - or run past the end of the buffer when
    // `i` is the last particle. A surplus entry therefore means the host's cell
    // table and this distance test disagree; it is dropped instead of written, and
    // `bucket_len` stays the number of entries the read passes see.
    uint begin = offsets[i];
    uint capacity = offsets[i + 1u] - begin;
    uint n = 0u;
    // The host pre-expands the 27-cell neighbourhood into `cells`, with
    // `0xFFFFFFFF` marking an out-of-range or empty cell.
    for (uint c = 0u; c < NEIGHBOR_CELLS; c = c + 1u) {
        uint slot = cells[base + c];
        if (slot == EMPTY_SLOT) {
            continue;
        }
        uint start = cell_starts[slot];
        uint end = cell_starts[slot + 1u];
        for (uint j = start; j < end; j = j + 1u) {
            if (j == i) {
                continue;
            }
            float3 d = pi - pos_mass[j].xyz;
            if (dot3(d, d) < params.h2) {
                if (n >= capacity) {
                    continue;
                }
                neighbors[begin + n] = j;
                n = n + 1u;
            }
        }
    }
    for (uint a = 1u; a < n; a = a + 1u) {
        uint value = neighbors[begin + a];
        uint b = a;
        while (b > 0u && neighbors[begin + b - 1u] > value) {
            neighbors[begin + b] = neighbors[begin + b - 1u];
            b = b - 1u;
        }
        neighbors[begin + b] = value;
    }
    bucket_len[i] = n;
}

// Pass 2: poly6 density sum, then the equation of state.
__kernel void mps_fluid_density(
    const FluidParams params,
    __global const float4 *pos_mass,
    __global const uint *offsets,
    __global const uint *neighbors,
    __global float4 *rho_pres,
    __global const uint *bucket_len)
{
    uint i = (uint)get_global_id(0);
    if (i >= params.count) {
        return;
    }
    float3 pi = pos_mass[i].xyz;
    float mi = pos_mass[i].w;
    // The self term `W(0) * m_i`, with `W(0) = poly6_k * h^6`.
    float rho = params.poly6_k * params.h2 * params.h2 * params.h2 * mi;
    uint begin = offsets[i];
    uint end = begin + bucket_len[i];
    for (uint k = begin; k < end; k = k + 1u) {
        uint j = neighbors[k];
        float3 d = pi - pos_mass[j].xyz;
        float d2 = dot3(d, d);
        if (d2 < params.h2) {
            float diff = params.h2 - d2;
            rho = rho + pos_mass[j].w * (params.poly6_k * diff * diff * diff);
        }
    }
    if (rho < 1e-9f) {
        rho = 1e-9f;
    }
    float scaled = params.gas_constant * (rho - params.rest_density);
    float pressure = scaled > 0.0f ? scaled : 0.0f;
    rho_pres[i] = pack_row((float3)(rho, pressure, 0.0f), 0.0f);
}

// The deterministic separation axis of a coincident pair, mirroring the CPU
// `SphKernels::axis`: `(i + j) % 3` selects the axis and the sign is negative.
static inline float3 coincident_axis(uint i, uint j) {
    uint selector = (i + j) % 3u;
    if (selector == 0u) {
        return (float3)(-1.0f, 0.0f, 0.0f);
    }
    if (selector == 1u) {
        return (float3)(0.0f, -1.0f, 0.0f);
    }
    return (float3)(0.0f, 0.0f, -1.0f);
}

// Pass 3: the pressure gradient, the viscosity Laplacian and the centroid.
__kernel void mps_fluid_force(
    const FluidParams params,
    __global const float4 *pos_mass,
    __global const float4 *vel,
    __global const float4 *rho_pres,
    __global const uint *offsets,
    __global const uint *neighbors,
    __global const uint *bucket_len,
    __global float4 *out)
{
    uint i = (uint)get_global_id(0);
    if (i >= params.count) {
        return;
    }
    float3 pi = pos_mass[i].xyz;
    float3 vi = vel[i].xyz;
    float rho_i = rho_pres[i].x;
    float p_i = rho_pres[i].y;
    float p_over_rho_i2 = p_i / (rho_i * rho_i);

    float3 pressure = (float3)(0.0f, 0.0f, 0.0f);
    float3 viscosity = (float3)(0.0f, 0.0f, 0.0f);
    float3 centroid = (float3)(0.0f, 0.0f, 0.0f);
    float count = 0.0f;

    uint begin = offsets[i];
    uint end = begin + bucket_len[i];
    for (uint k = begin; k < end; k = k + 1u) {
        uint j = neighbors[k];
        float3 pj = pos_mass[j].xyz;
        float3 rij = pi - pj;
        float d2 = dot3(rij, rij);
        if (d2 >= params.h2) {
            continue;
        }
        float mj = pos_mass[j].w;
        float rho_j = rho_pres[j].x;
        float p_j = rho_pres[j].y;
        float p_over_rho_j2 = p_j / (rho_j * rho_j);

        // Spiky gradient, pointing from j to i.
        float3 grad;
        if (d2 <= params.coincident_epsilon) {
            float fallback =
                params.spiky_k * (params.h - 1e-9f) * (params.h - 1e-9f);
            grad = coincident_axis(i, j) * fallback;
        } else {
            float d = sqrt(d2);
            float diff = params.h - d;
            float scale = -params.spiky_k * diff * diff / d;
            grad = rij * scale;
        }
        pressure = pressure + grad * (mj * (p_over_rho_i2 + p_over_rho_j2));

        // Viscosity Laplacian `45/(pi h^6) (h - d)`. The grouping
        // `((m_j * dv) / rho_j) * lap` is the reference's, not a reassociated one.
        float lap = (params.h - sqrt(d2)) * params.visc_k;
        float3 dv = vel[j].xyz - vi;
        float3 term = mj * dv / rho_j * lap;
        viscosity = viscosity + term;

        centroid = centroid + pj;
        count = count + 1.0f;
    }

    uint base = i * 3u;
    out[base] = pack_row(pressure, count);
    out[base + 1u] = pack_row(viscosity, 0.0f);
    out[base + 2u] = pack_row(centroid, 0.0f);
}
"#;

/// The soft-body strain limiter: `measure_edges` and `project_particles`.
const SOFT: &str = r#"
// Pass A: one edge per work-item. The direction `a -> b` and, when the edge is
// stretched past the limit, how much of it has to be folded back. Everything is
// read from the frozen position snapshot, which is what makes the sweep
// order-independent.
__kernel void mps_soft_measure_edges(
    uint edge_count,
    float limit,
    __global const float4 *positions,
    __global const uint *edge_ends,
    __global const float *edge_rest,
    __global float4 *edge_dir,
    __global float *edge_excess)
{
    uint e = (uint)get_global_id(0);
    if (e >= edge_count) {
        return;
    }
    uint a = edge_ends[2u * e];
    uint b = edge_ends[2u * e + 1u];
    float3 d = positions[b].xyz - positions[a].xyz;
    float length = sqrt(dot3(d, d));
    float rest = edge_rest[e] > 1.0e-9f ? edge_rest[e] : 1.0e-9f;
    float3 dir = (float3)(0.0f, 0.0f, 0.0f);
    float excess = 0.0f;
    if (length > 1.0e-9f) {
        dir = d / length;
        // `strain = length / rest - 1`; the excess is measured against
        // `rest * (1 + limit)`, so a compressed or a tension-only edge
        // produces none.
        float strain = length / rest - 1.0f;
        if (strain > limit) {
            excess = length - rest - rest * limit;
        }
    }
    edge_dir[e] = pack_row(dir, 0.0f);
    edge_excess[e] = excess;
}

// Pass B: one particle per work-item. It reduces its incident edges in ascending
// edge order (the incidence table is built in edge order) and takes one
// under-relaxed step.
__kernel void mps_soft_project_particles(
    uint particle_count,
    float omega,
    __global float4 *positions,
    __global const float *inv_mass,
    __global const uint *edge_ends,
    __global const uint *inc_starts,
    __global const uint *inc_edges,
    __global const float4 *edge_dir,
    __global const float *edge_excess)
{
    uint i = (uint)get_global_id(0);
    if (i >= particle_count) {
        return;
    }
    float im = inv_mass[i];
    if (im <= 0.0f) {
        return;
    }
    uint first = inc_starts[i];
    uint last = inc_starts[i + 1u];
    if (last <= first) {
        return;
    }
    float3 delta = (float3)(0.0f, 0.0f, 0.0f);
    for (uint k = first; k < last; k = k + 1u) {
        uint e = inc_edges[k];
        float excess = edge_excess[e];
        if (excess <= 0.0f) {
            continue;
        }
        uint a = edge_ends[2u * e];
        uint b = edge_ends[2u * e + 1u];
        float ima = inv_mass[a];
        float imb = inv_mass[b];
        float total = ima + imb;
        if (total <= 0.0f) {
            continue;
        }
        float share = excess / total;
        float3 dir = edge_dir[e].xyz;
        if (a == i) {
            delta = delta + dir * (share * ima);
        } else {
            delta = delta - dir * (share * imb);
        }
    }
    float degree = (float)(last - first);
    float relax = omega / degree;
    float3 moved = positions[i].xyz + delta * relax;
    positions[i] = pack_row(moved, 0.0f);
}
"#;

/// The rigid contact relaxation: `solve_points` and `scatter_bodies`.
const RIGID: &str = r#"
// `vec4` rows per body: `[lin.xyz, 0]`, `[ang.xyz, 0]`, `[inv_mass.xyz, 0]`,
// then the three rows of the symmetric world inverse inertia.
#define BODY_STRIDE 6u
// `vec4` rows per contact point: `[normal.xyz, eff_inv_mass]`, `arm_a.xyz`,
// `arm_b.xyz`, `[bias, 0, 0, 0]`.
#define POINT_GEO_STRIDE 4u

static inline float3 body_linear(__global const float4 *body_data, uint slot) {
    return body_data[slot * BODY_STRIDE].xyz;
}

static inline float3 body_angular(__global const float4 *body_data, uint slot) {
    return body_data[slot * BODY_STRIDE + 1u].xyz;
}

// Per-axis inverse mass, so a body with a locked axis does not respond along it.
static inline float3 body_inv_mass(__global const float4 *body_data, uint slot) {
    return body_data[slot * BODY_STRIDE + 2u].xyz;
}

// `inv_inertia * v` for the symmetric 3x3 stored in the body's three rows.
static inline float3 mul_inv_inertia(
    __global const float4 *body_data,
    uint slot,
    float3 v)
{
    uint base = slot * BODY_STRIDE + 3u;
    return (float3)(
        dot3(body_data[base].xyz, v),
        dot3(body_data[base + 1u].xyz, v),
        dot3(body_data[base + 2u].xyz, v));
}

// Pass A: one impulse delta per contact point, from the frozen velocity snapshot.
__kernel void mps_rigid_solve_points(
    uint point_count,
    float omega,
    __global const float4 *body_data,
    __global const float4 *point_geo,
    __global const uint *point_ids,
    __global float4 *point_impulse)
{
    uint p = (uint)get_global_id(0);
    if (p >= point_count) {
        return;
    }
    uint ia = point_ids[2u * p];
    uint ib = point_ids[2u * p + 1u];
    float4 normal_row = point_geo[p * POINT_GEO_STRIDE];
    float3 normal = normal_row.xyz;
    float3 arm_a = point_geo[p * POINT_GEO_STRIDE + 1u].xyz;
    float3 arm_b = point_geo[p * POINT_GEO_STRIDE + 2u].xyz;
    float bias = point_geo[p * POINT_GEO_STRIDE + 3u].x;

    float3 va = body_linear(body_data, ia) + cross3(body_angular(body_data, ia), arm_a);
    float3 vb = body_linear(body_data, ib) + cross3(body_angular(body_data, ib), arm_b);
    // `vn + bias` is the excess closing speed: zero for a touching point and
    // `dist / dt`-limited for a speculative one (see the CPU reference).
    float vn = dot3(normal, vb - va) + bias;

    // Drive the excess closing speed to zero. The accumulated impulse is clamped
    // at zero: a contact can push a pair apart but never pull it together, so
    // this cannot add energy. `omega` under-relaxes the step, which is what keeps
    // a Jacobi sweep over a tall stack from overshooting its own contacts.
    float lambda = point_impulse[p].x;
    float next = lambda - omega * normal_row.w * vn;
    if (next < 0.0f) {
        next = 0.0f;
    }
    point_impulse[p] = pack_row((float3)(next, next - lambda, 0.0f), 0.0f);
}

// Pass B: reduce every point's delta onto its bodies, in CSR order.
__kernel void mps_rigid_scatter_bodies(
    uint body_count,
    __global float4 *body_data,
    __global const float4 *point_geo,
    __global const float4 *point_impulse,
    __global const uint *csr_offsets,
    __global const uint *csr_entries)
{
    uint b = (uint)get_global_id(0);
    if (b >= body_count) {
        return;
    }
    float3 linear = body_linear(body_data, b);
    float3 angular = body_angular(body_data, b);
    float3 inv_mass = body_inv_mass(body_data, b);

    uint start = csr_offsets[b];
    uint end = csr_offsets[b + 1u];
    for (uint e = start; e < end; e = e + 1u) {
        uint p = csr_entries[2u * e];
        uint side = csr_entries[2u * e + 1u];
        float delta = point_impulse[p].y;
        float3 normal = point_geo[p * POINT_GEO_STRIDE].xyz;
        float3 impulse = normal * delta;
        if (side == 1u) {
            float3 arm = point_geo[p * POINT_GEO_STRIDE + 2u].xyz;
            linear = linear + impulse * inv_mass;
            angular = angular + mul_inv_inertia(body_data, b, cross3(arm, impulse));
        } else {
            float3 arm = point_geo[p * POINT_GEO_STRIDE + 1u].xyz;
            linear = linear - impulse * inv_mass;
            angular = angular - mul_inv_inertia(body_data, b, cross3(arm, impulse));
        }
    }

    body_data[b * BODY_STRIDE] = pack_row(linear, 0.0f);
    body_data[b * BODY_STRIDE + 1u] = pack_row(angular, 0.0f);
}
"#;

/// The whole fluid translation unit.
pub fn fluid_source() -> String {
    join(PRELUDE, FLUID)
}

/// The whole soft-body translation unit.
pub fn soft_source() -> String {
    join(PRELUDE, SOFT)
}

/// The whole contact translation unit.
pub fn rigid_source() -> String {
    join(PRELUDE, RIGID)
}

/// The name a program reports in build diagnostics.
pub const FLUID_NAME: &str = "mps-fluid";
/// The name a program reports in build diagnostics.
pub const SOFT_NAME: &str = "mps-soft";
/// The name a program reports in build diagnostics.
pub const RIGID_NAME: &str = "mps-rigid";

/// The kernel entry points, by the names `clCreateKernel` looks up.
pub const FLUID_GATHER: &str = "mps_fluid_gather";
/// [`FLUID_GATHER`]'s sibling.
pub const FLUID_DENSITY: &str = "mps_fluid_density";
/// [`FLUID_GATHER`]'s sibling.
pub const FLUID_FORCE: &str = "mps_fluid_force";
/// The soft stage's first pass.
pub const SOFT_MEASURE_EDGES: &str = "mps_soft_measure_edges";
/// The soft stage's second pass.
pub const SOFT_PROJECT_PARTICLES: &str = "mps_soft_project_particles";
/// The contact stage's first pass.
pub const RIGID_SOLVE_POINTS: &str = "mps_rigid_solve_points";
/// The contact stage's second pass.
pub const RIGID_SCATTER_BODIES: &str = "mps_rigid_scatter_bodies";

fn join(prelude: &str, body: &str) -> String {
    format!("{prelude}\n{body}")
}
