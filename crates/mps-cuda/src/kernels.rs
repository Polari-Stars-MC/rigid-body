//! The CUDA C sources of the three stages, embedded as strings.
//!
//! # Why strings
//!
//! NVRTC compiles text at run time, so the kernels live in the binary as string
//! literals instead of `.cu` files: the Rust build never invokes a CUDA compiler,
//! needs no build script, and the crate builds on a machine with no toolkit.
//!
//! # Translation rules
//!
//! The WGSL of `mps-wgpu` is the specification, and these kernels reproduce it
//! operation by operation: same layouts, same grouping of every multiply and
//! divide, same accumulation order. The differences are only those the language
//! forces:
//!
//! * NVRTC is given no include path, so each translation unit starts with
//!   [`PRELUDE`], which declares its own 3- and 4-lane types and the vector
//!   helpers. Only the built-in launch variables (`blockIdx`, `threadIdx`,
//!   `blockDim`) and `sqrtf` are taken from CUDA.
//! * A WGSL workgroup is a flat block here: one thread per particle, edge or
//!   contact point, `abi::WORKGROUP_SIZE` threads per block, and the bounds test
//!   the WGSL performs on `global_invocation_id` is performed on the computed
//!   index.
//! * The WGSL uniform block becomes either a by-value `struct` argument (fluid,
//!   whose parameters are the ABI's own 48-byte block) or plain scalar kernel
//!   arguments (soft and rigid, which pass an under-relaxation factor and two
//!   counts). No f32 bit-casting is needed: a float is a kernel argument here.
//! * `max`/`min` are written as comparisons, so the kernels depend on no math
//!   header at all; `sqrtf` is the only library call, and it compiles to the
//!   correctly rounded `sqrt.rn.f32`, the same instruction the WGSL `sqrt`
//!   becomes.
//!
//! Bit-exactness with the CPU reference is not claimed for the same reason the
//! WGSL backend does not claim it: the compiler may contract `a * b + c` into an
//! FMA. The parity tests compare within a relative tolerance.

/// The helpers every translation unit opens with.
///
/// `Vec3` is the in-register form of a three-lane quantity and `Vec4` the layout
/// of one 16-byte device row, which is what the ABI's `vec4` lanes are.
const PRELUDE: &str = r#"
struct Vec3 {
    float x;
    float y;
    float z;
};

struct __align__(16) Vec4 {
    float x;
    float y;
    float z;
    float w;
};

__device__ __forceinline__ Vec3 make_vec3(float x, float y, float z) {
    Vec3 v;
    v.x = x;
    v.y = y;
    v.z = z;
    return v;
}

__device__ __forceinline__ Vec3 row_xyz(Vec4 row) {
    return make_vec3(row.x, row.y, row.z);
}

__device__ __forceinline__ Vec4 pack_row(Vec3 v, float w) {
    Vec4 row;
    row.x = v.x;
    row.y = v.y;
    row.z = v.z;
    row.w = w;
    return row;
}

__device__ __forceinline__ Vec3 add_vec3(Vec3 a, Vec3 b) {
    return make_vec3(a.x + b.x, a.y + b.y, a.z + b.z);
}

__device__ __forceinline__ Vec3 sub_vec3(Vec3 a, Vec3 b) {
    return make_vec3(a.x - b.x, a.y - b.y, a.z - b.z);
}

// Component-wise product of two three-lane quantities, as a WGSL `vec3 * vec3`.
__device__ __forceinline__ Vec3 mul_vec3(Vec3 a, Vec3 b) {
    return make_vec3(a.x * b.x, a.y * b.y, a.z * b.z);
}

__device__ __forceinline__ Vec3 scale_vec3(Vec3 a, float s) {
    return make_vec3(a.x * s, a.y * s, a.z * s);
}

__device__ __forceinline__ float dot_vec3(Vec3 a, Vec3 b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

__device__ __forceinline__ Vec3 cross_vec3(Vec3 a, Vec3 b) {
    return make_vec3(
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x);
}
"#;

/// The fluid pair stage: `gather`, `density`, `force`.
///
/// The bindings the WGSL passes use map one to one onto pointer arguments, and
/// the three passes are separate kernels launched in order, which is the
/// ordering a WGSL compute pass gets from its dispatches.
const FLUID: &str = r#"
// The ABI's 48-byte parameter block, field for field: seven floats, the particle
// count, the coincident-pair threshold and three padding words.
struct FluidParams {
    float h;
    float h2;
    float poly6_k;
    float spiky_k;
    float visc_k;
    float gas_constant;
    float rest_density;
    unsigned int count;
    float coincident_epsilon;
    float pad0;
    float pad1;
    float pad2;
};

#define NEIGHBOR_CELLS 27u
#define EMPTY_SLOT 0xFFFFFFFFu

// Pass 1: reserve and fill one neighbour bucket per particle.
//
// Each particle owns the slot range `offsets[i] .. offsets[i + 1]` that the host
// reserved, so no atomic is needed: the write target is known before the thread
// starts. The bucket is then insertion-sorted ascending by neighbour slot, which
// is the canonical order of the CPU reference, so the two read passes accumulate
// in exactly the same order.
extern "C" __global__ void mps_fluid_gather(
    const struct FluidParams params,
    const Vec4 *__restrict__ pos_mass,
    const unsigned int *__restrict__ cells,
    const unsigned int *__restrict__ offsets,
    unsigned int *__restrict__ neighbors,
    const unsigned int *__restrict__ cell_starts,
    unsigned int *__restrict__ bucket_len)
{
    unsigned int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= params.count) {
        return;
    }
    Vec3 pi = row_xyz(pos_mass[i]);
    unsigned int base = i * (NEIGHBOR_CELLS + 1u);
    // The reservation `offsets[i + 1] - offsets[i]` is the exact number of slots
    // the host counted for this particle, and `neighbors` holds exactly
    // `offsets[count]` words. A write past the reservation would either land in
    // the slots of the next particle - every lane owns an adjacent range, so that
    // is a race, not a cosmetic error - or run past the end of the buffer when `i`
    // is the last particle. A surplus entry therefore means the host's cell table
    // and this distance test disagree; it is dropped instead of written, and
    // `bucket_len` stays the number of entries the read passes see.
    unsigned int begin = offsets[i];
    unsigned int capacity = offsets[i + 1u] - begin;
    unsigned int n = 0u;
    // The host pre-expands the 27-cell neighbourhood into `cells`, with
    // `0xFFFFFFFF` marking an out-of-range or empty cell.
    for (unsigned int c = 0u; c < NEIGHBOR_CELLS; c = c + 1u) {
        unsigned int slot = cells[base + c];
        if (slot == EMPTY_SLOT) {
            continue;
        }
        unsigned int start = cell_starts[slot];
        unsigned int end = cell_starts[slot + 1u];
        for (unsigned int j = start; j < end; j = j + 1u) {
            if (j == i) {
                continue;
            }
            Vec3 d = sub_vec3(pi, row_xyz(pos_mass[j]));
            if (dot_vec3(d, d) < params.h2) {
                if (n >= capacity) {
                    continue;
                }
                neighbors[begin + n] = j;
                n = n + 1u;
            }
        }
    }
    for (unsigned int a = 1u; a < n; a = a + 1u) {
        unsigned int value = neighbors[begin + a];
        unsigned int b = a;
        while (b > 0u && neighbors[begin + b - 1u] > value) {
            neighbors[begin + b] = neighbors[begin + b - 1u];
            b = b - 1u;
        }
        neighbors[begin + b] = value;
    }
    bucket_len[i] = n;
}

// Pass 2: poly6 density sum, then the equation of state.
extern "C" __global__ void mps_fluid_density(
    const struct FluidParams params,
    const Vec4 *__restrict__ pos_mass,
    const unsigned int *__restrict__ offsets,
    const unsigned int *__restrict__ neighbors,
    Vec4 *__restrict__ rho_pres,
    const unsigned int *__restrict__ bucket_len)
{
    unsigned int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= params.count) {
        return;
    }
    Vec3 pi = row_xyz(pos_mass[i]);
    float mi = pos_mass[i].w;
    // The self term `W(0) * m_i`, with `W(0) = poly6_k * h^6`.
    float rho = params.poly6_k * params.h2 * params.h2 * params.h2 * mi;
    unsigned int begin = offsets[i];
    unsigned int end = begin + bucket_len[i];
    for (unsigned int k = begin; k < end; k = k + 1u) {
        unsigned int j = neighbors[k];
        Vec3 d = sub_vec3(pi, row_xyz(pos_mass[j]));
        float d2 = dot_vec3(d, d);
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
    rho_pres[i] = pack_row(make_vec3(rho, pressure, 0.0f), 0.0f);
}

// The deterministic separation axis of a coincident pair, mirroring the CPU
// `SphKernels::axis`: `(i + j) % 3` selects the axis and the sign is negative.
__device__ __forceinline__ Vec3 coincident_axis(unsigned int i, unsigned int j) {
    unsigned int selector = (i + j) % 3u;
    if (selector == 0u) {
        return make_vec3(-1.0f, 0.0f, 0.0f);
    }
    if (selector == 1u) {
        return make_vec3(0.0f, -1.0f, 0.0f);
    }
    return make_vec3(0.0f, 0.0f, -1.0f);
}

// Pass 3: the pressure gradient, the viscosity Laplacian and the centroid.
extern "C" __global__ void mps_fluid_force(
    const struct FluidParams params,
    const Vec4 *__restrict__ pos_mass,
    const Vec4 *__restrict__ vel,
    const Vec4 *__restrict__ rho_pres,
    const unsigned int *__restrict__ offsets,
    const unsigned int *__restrict__ neighbors,
    const unsigned int *__restrict__ bucket_len,
    Vec4 *__restrict__ out)
{
    unsigned int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= params.count) {
        return;
    }
    Vec3 pi = row_xyz(pos_mass[i]);
    Vec3 vi = row_xyz(vel[i]);
    float rho_i = rho_pres[i].x;
    float p_i = rho_pres[i].y;
    float p_over_rho_i2 = p_i / (rho_i * rho_i);

    Vec3 pressure = make_vec3(0.0f, 0.0f, 0.0f);
    Vec3 viscosity = make_vec3(0.0f, 0.0f, 0.0f);
    Vec3 centroid = make_vec3(0.0f, 0.0f, 0.0f);
    float count = 0.0f;

    unsigned int begin = offsets[i];
    unsigned int end = begin + bucket_len[i];
    for (unsigned int k = begin; k < end; k = k + 1u) {
        unsigned int j = neighbors[k];
        Vec3 pj = row_xyz(pos_mass[j]);
        Vec3 rij = sub_vec3(pi, pj);
        float d2 = dot_vec3(rij, rij);
        if (d2 >= params.h2) {
            continue;
        }
        float mj = pos_mass[j].w;
        float rho_j = rho_pres[j].x;
        float p_j = rho_pres[j].y;
        float p_over_rho_j2 = p_j / (rho_j * rho_j);

        // Spiky gradient, pointing from j to i.
        Vec3 grad;
        if (d2 <= params.coincident_epsilon) {
            float fallback =
                params.spiky_k * (params.h - 1e-9f) * (params.h - 1e-9f);
            grad = scale_vec3(coincident_axis(i, j), fallback);
        } else {
            float d = sqrtf(d2);
            float diff = params.h - d;
            float scale = -params.spiky_k * diff * diff / d;
            grad = scale_vec3(rij, scale);
        }
        pressure = add_vec3(
            pressure,
            scale_vec3(grad, mj * (p_over_rho_i2 + p_over_rho_j2)));

        // Viscosity Laplacian `45/(pi h^6) (h - d)`. The grouping
        // `((m_j * dv) / rho_j) * lap` is the reference's, not a reassociated one.
        float lap = (params.h - sqrtf(d2)) * params.visc_k;
        Vec3 dv = sub_vec3(row_xyz(vel[j]), vi);
        Vec3 term = make_vec3(
            mj * dv.x / rho_j * lap,
            mj * dv.y / rho_j * lap,
            mj * dv.z / rho_j * lap);
        viscosity = add_vec3(viscosity, term);

        centroid = add_vec3(centroid, pj);
        count = count + 1.0f;
    }

    unsigned int base = i * 3u;
    out[base] = pack_row(pressure, count);
    out[base + 1u] = pack_row(viscosity, 0.0f);
    out[base + 2u] = pack_row(centroid, 0.0f);
}
"#;

/// The soft-body strain limiter: `measure_edges` and `project_particles`.
const SOFT: &str = r#"
// Pass A: one edge per thread. The direction `a -> b` and, when the edge is
// stretched past the limit, how much of it has to be folded back. Everything is
// read from the frozen position snapshot, which is what makes the sweep
// order-independent.
extern "C" __global__ void mps_soft_measure_edges(
    unsigned int edge_count,
    float limit,
    const Vec4 *__restrict__ positions,
    const unsigned int *__restrict__ edge_ends,
    const float *__restrict__ edge_rest,
    Vec4 *__restrict__ edge_dir,
    float *__restrict__ edge_excess)
{
    unsigned int e = blockIdx.x * blockDim.x + threadIdx.x;
    if (e >= edge_count) {
        return;
    }
    unsigned int a = edge_ends[2u * e];
    unsigned int b = edge_ends[2u * e + 1u];
    Vec3 d = sub_vec3(row_xyz(positions[b]), row_xyz(positions[a]));
    float length = sqrtf(dot_vec3(d, d));
    float rest = edge_rest[e] > 1.0e-9f ? edge_rest[e] : 1.0e-9f;
    Vec3 dir = make_vec3(0.0f, 0.0f, 0.0f);
    float excess = 0.0f;
    if (length > 1.0e-9f) {
        dir = make_vec3(d.x / length, d.y / length, d.z / length);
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

// Pass B: one particle per thread. It reduces its incident edges in ascending
// edge order (the incidence table is built in edge order) and takes one
// under-relaxed step.
extern "C" __global__ void mps_soft_project_particles(
    unsigned int particle_count,
    float omega,
    Vec4 *__restrict__ positions,
    const float *__restrict__ inv_mass,
    const unsigned int *__restrict__ edge_ends,
    const unsigned int *__restrict__ inc_starts,
    const unsigned int *__restrict__ inc_edges,
    const Vec4 *__restrict__ edge_dir,
    const float *__restrict__ edge_excess)
{
    unsigned int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= particle_count) {
        return;
    }
    float im = inv_mass[i];
    if (im <= 0.0f) {
        return;
    }
    unsigned int first = inc_starts[i];
    unsigned int last = inc_starts[i + 1u];
    if (last <= first) {
        return;
    }
    Vec3 delta = make_vec3(0.0f, 0.0f, 0.0f);
    for (unsigned int k = first; k < last; k = k + 1u) {
        unsigned int e = inc_edges[k];
        float excess = edge_excess[e];
        if (excess <= 0.0f) {
            continue;
        }
        unsigned int a = edge_ends[2u * e];
        unsigned int b = edge_ends[2u * e + 1u];
        float ima = inv_mass[a];
        float imb = inv_mass[b];
        float total = ima + imb;
        if (total <= 0.0f) {
            continue;
        }
        float share = excess / total;
        Vec3 dir = row_xyz(edge_dir[e]);
        if (a == i) {
            delta = add_vec3(delta, scale_vec3(dir, share * ima));
        } else {
            delta = sub_vec3(delta, scale_vec3(dir, share * imb));
        }
    }
    float degree = (float)(last - first);
    float relax = omega / degree;
    Vec3 moved = add_vec3(row_xyz(positions[i]), scale_vec3(delta, relax));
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

__device__ __forceinline__ Vec3 body_linear(const Vec4 *body_data, unsigned int slot) {
    return row_xyz(body_data[slot * BODY_STRIDE]);
}

__device__ __forceinline__ Vec3 body_angular(const Vec4 *body_data, unsigned int slot) {
    return row_xyz(body_data[slot * BODY_STRIDE + 1u]);
}

// Per-axis inverse mass, so a body with a locked axis does not respond along it.
__device__ __forceinline__ Vec3 body_inv_mass(const Vec4 *body_data, unsigned int slot) {
    return row_xyz(body_data[slot * BODY_STRIDE + 2u]);
}

// `inv_inertia * v` for the symmetric 3x3 stored in the body's three rows.
__device__ __forceinline__ Vec3 mul_inv_inertia(
    const Vec4 *body_data,
    unsigned int slot,
    Vec3 v)
{
    unsigned int base = slot * BODY_STRIDE + 3u;
    return make_vec3(
        dot_vec3(row_xyz(body_data[base]), v),
        dot_vec3(row_xyz(body_data[base + 1u]), v),
        dot_vec3(row_xyz(body_data[base + 2u]), v));
}

// Pass A: one impulse delta per contact point, from the frozen velocity snapshot.
extern "C" __global__ void mps_rigid_solve_points(
    unsigned int point_count,
    float omega,
    const Vec4 *__restrict__ body_data,
    const Vec4 *__restrict__ point_geo,
    const unsigned int *__restrict__ point_ids,
    Vec4 *__restrict__ point_impulse)
{
    unsigned int p = blockIdx.x * blockDim.x + threadIdx.x;
    if (p >= point_count) {
        return;
    }
    unsigned int ia = point_ids[2u * p];
    unsigned int ib = point_ids[2u * p + 1u];
    Vec4 normal_row = point_geo[p * POINT_GEO_STRIDE];
    Vec3 normal = row_xyz(normal_row);
    Vec3 arm_a = row_xyz(point_geo[p * POINT_GEO_STRIDE + 1u]);
    Vec3 arm_b = row_xyz(point_geo[p * POINT_GEO_STRIDE + 2u]);
    float bias = point_geo[p * POINT_GEO_STRIDE + 3u].x;

    Vec3 va = add_vec3(
        body_linear(body_data, ia),
        cross_vec3(body_angular(body_data, ia), arm_a));
    Vec3 vb = add_vec3(
        body_linear(body_data, ib),
        cross_vec3(body_angular(body_data, ib), arm_b));
    // `vn + bias` is the excess closing speed: zero for a touching point and
    // `dist / dt`-limited for a speculative one (see the CPU reference).
    float vn = dot_vec3(normal, sub_vec3(vb, va)) + bias;

    // Drive the excess closing speed to zero. The accumulated impulse is clamped
    // at zero: a contact can push a pair apart but never pull it together, so
    // this cannot add energy. `omega` under-relaxes the step, which is what keeps
    // a Jacobi sweep over a tall stack from overshooting its own contacts.
    float lambda = point_impulse[p].x;
    float next = lambda - omega * normal_row.w * vn;
    if (next < 0.0f) {
        next = 0.0f;
    }
    point_impulse[p] = pack_row(make_vec3(next, next - lambda, 0.0f), 0.0f);
}

// Pass B: reduce every point's delta onto its bodies, in CSR order.
extern "C" __global__ void mps_rigid_scatter_bodies(
    unsigned int body_count,
    Vec4 *__restrict__ body_data,
    const Vec4 *__restrict__ point_geo,
    const Vec4 *__restrict__ point_impulse,
    const unsigned int *__restrict__ csr_offsets,
    const unsigned int *__restrict__ csr_entries)
{
    unsigned int b = blockIdx.x * blockDim.x + threadIdx.x;
    if (b >= body_count) {
        return;
    }
    Vec3 linear = body_linear(body_data, b);
    Vec3 angular = body_angular(body_data, b);
    Vec3 inv_mass = body_inv_mass(body_data, b);

    unsigned int start = csr_offsets[b];
    unsigned int end = csr_offsets[b + 1u];
    for (unsigned int e = start; e < end; e = e + 1u) {
        unsigned int p = csr_entries[2u * e];
        unsigned int side = csr_entries[2u * e + 1u];
        float delta = point_impulse[p].y;
        Vec3 normal = row_xyz(point_geo[p * POINT_GEO_STRIDE]);
        Vec3 impulse = scale_vec3(normal, delta);
        if (side == 1u) {
            Vec3 arm = row_xyz(point_geo[p * POINT_GEO_STRIDE + 2u]);
            linear = add_vec3(linear, mul_vec3(impulse, inv_mass));
            angular = add_vec3(
                angular,
                mul_inv_inertia(body_data, b, cross_vec3(arm, impulse)));
        } else {
            Vec3 arm = row_xyz(point_geo[p * POINT_GEO_STRIDE + 1u]);
            linear = sub_vec3(linear, mul_vec3(impulse, inv_mass));
            angular = sub_vec3(
                angular,
                mul_inv_inertia(body_data, b, cross_vec3(arm, impulse)));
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

/// The name a module reports in NVRTC diagnostics.
pub const FLUID_NAME: &str = "mps-fluid";
/// The name a module reports in NVRTC diagnostics.
pub const SOFT_NAME: &str = "mps-soft";
/// The name a module reports in NVRTC diagnostics.
pub const RIGID_NAME: &str = "mps-rigid";

/// The kernel entry points, by the names `cuModuleGetFunction` looks up.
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
