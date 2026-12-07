/*
 * The rigid-body contact relaxation: two passes, launched alternately
 * `iterations` times on one stream.
 *
 * Each entry point mirrors one compute pass of the wgpu backend, which is the
 * specification for this file (crates/mps-wgpu/src/rigid_kernel.rs):
 *
 *   mps_rigid_solve_points   - `solve_points`: one lane per contact point. It reads
 *                              the frozen velocities, computes the point's impulse
 *                              delta and clamps the accumulated impulse at zero, so
 *                              a contact can push a pair apart but never pull it
 *                              together and the sweep cannot inject energy.
 *   mps_rigid_scatter_bodies - `scatter_bodies`: one lane per body. It walks that
 *                              body's CSR entry list and applies the accumulated
 *                              deltas in that order, which the host packing fixed.
 *
 * Layouts are the ABI's: `body_rows` is `body_count * 24` reals, six `vec4` rows
 * per body (`[lin.xyz, 0]`, `[ang.xyz, 0]`, `[inv_mass.xyz, 0]`, then the three
 * rows of the symmetric world inverse inertia); `point_geo` is `point_count * 16`
 * reals, four `vec4` rows per point (`[normal.xyz, eff_inv_mass]`, `arm_a.xyz`,
 * `arm_b.xyz`, `[bias, 0, 0, 0]`); `point_ids` is `point_count * 2` words;
 * `csr_offsets` is `body_count + 1` words and `csr_entries` is `entry_count * 2`
 * words of `(point, side)`, `side` 0 for body A and 1 for body B. `point_impulse`
 * is this stage's own scratch, one `vec4` per point as `[accumulated, delta, 0,
 * 0]`.
 *
 * Determinism: both passes are Jacobi, one lane per item, and the CSR order is the
 * host's, so every float sum happens in the CPU reference's order.
 *
 * This file could not be compiled where this crate was written (no CANN toolkit
 * there). It is deliberately the smallest thing a CANN machine has to fix up: one
 * statement per line of the WGSL, every parameter an argument, no globals, no
 * allocation and no header of our own.
 */

#include "kernel_operator.h"

using namespace AscendC;

#define MPS_BODY_STRIDE 6u
#define MPS_POINT_GEO_STRIDE 4u

/* Three lanes carried in registers. The device rows are `vec4`. */
struct MpsVec3 {
    float x;
    float y;
    float z;
};

__aicore__ inline MpsVec3 mps_make(float x, float y, float z) {
    MpsVec3 v;
    v.x = x;
    v.y = y;
    v.z = z;
    return v;
}

/* The `xyz` lanes of row `index`. */
__aicore__ inline MpsVec3 mps_row(__gm__ float *rows, uint32_t index) {
    return mps_make(rows[index * 4u], rows[index * 4u + 1u], rows[index * 4u + 2u]);
}

__aicore__ inline float mps_lane_w(__gm__ float *rows, uint32_t index) {
    return rows[index * 4u + 3u];
}

__aicore__ inline void mps_store(__gm__ float *rows, uint32_t index, MpsVec3 v, float w) {
    rows[index * 4u] = v.x;
    rows[index * 4u + 1u] = v.y;
    rows[index * 4u + 2u] = v.z;
    rows[index * 4u + 3u] = w;
}

__aicore__ inline MpsVec3 mps_add(MpsVec3 a, MpsVec3 b) {
    return mps_make(a.x + b.x, a.y + b.y, a.z + b.z);
}

__aicore__ inline MpsVec3 mps_sub(MpsVec3 a, MpsVec3 b) {
    return mps_make(a.x - b.x, a.y - b.y, a.z - b.z);
}

/* Component-wise product, as a WGSL `vec3 * vec3`. */
__aicore__ inline MpsVec3 mps_mul(MpsVec3 a, MpsVec3 b) {
    return mps_make(a.x * b.x, a.y * b.y, a.z * b.z);
}

__aicore__ inline MpsVec3 mps_scale(MpsVec3 a, float s) {
    return mps_make(a.x * s, a.y * s, a.z * s);
}

__aicore__ inline float mps_dot(MpsVec3 a, MpsVec3 b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

__aicore__ inline MpsVec3 mps_cross(MpsVec3 a, MpsVec3 b) {
    return mps_make(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}

__aicore__ inline MpsVec3 mps_body_row(__gm__ float *body_rows, uint32_t slot, uint32_t row) {
    return mps_row(body_rows, slot * MPS_BODY_STRIDE + row);
}

__aicore__ inline MpsVec3 mps_point_row(__gm__ float *point_geo, uint32_t p, uint32_t row) {
    return mps_row(point_geo, p * MPS_POINT_GEO_STRIDE + row);
}

/* `inv_inertia * v` for the symmetric 3x3 stored in the body's three rows. */
__aicore__ inline MpsVec3 mps_mul_inv_inertia(__gm__ float *body_rows, uint32_t slot, MpsVec3 v) {
    const uint32_t base = slot * MPS_BODY_STRIDE + 3u;
    return mps_make(
        mps_dot(mps_row(body_rows, base), v),
        mps_dot(mps_row(body_rows, base + 1u), v),
        mps_dot(mps_row(body_rows, base + 2u), v));
}

/* Pass A: one impulse delta per contact point, from the frozen snapshot. */
extern "C" __global__ __aicore__ void mps_rigid_solve_points(
    const uint32_t point_count,
    const float omega,
    GM_ADDR body_rows,
    GM_ADDR point_geo,
    GM_ADDR point_ids,
    GM_ADDR point_impulse) {
    __gm__ float *bodies = reinterpret_cast<__gm__ float *>(body_rows);
    __gm__ float *geometry = reinterpret_cast<__gm__ float *>(point_geo);
    __gm__ uint32_t *ids = reinterpret_cast<__gm__ uint32_t *>(point_ids);
    __gm__ float *impulses = reinterpret_cast<__gm__ float *>(point_impulse);

    const uint32_t block = static_cast<uint32_t>(GetBlockIdx());
    const uint32_t blocks = static_cast<uint32_t>(GetBlockNum());
    for (uint32_t p = block; p < point_count; p += blocks) {
        const uint32_t ia = ids[2u * p];
        const uint32_t ib = ids[2u * p + 1u];
        const uint32_t normal_row = p * MPS_POINT_GEO_STRIDE;
        const MpsVec3 normal = mps_row(geometry, normal_row);
        const float effective_inv_mass = mps_lane_w(geometry, normal_row);
        const MpsVec3 arm_a = mps_point_row(geometry, p, 1u);
        const MpsVec3 arm_b = mps_point_row(geometry, p, 2u);
        const float bias = mps_row(geometry, p * MPS_POINT_GEO_STRIDE + 3u).x;

        const MpsVec3 va = mps_add(
            mps_body_row(bodies, ia, 0u),
            mps_cross(mps_body_row(bodies, ia, 1u), arm_a));
        const MpsVec3 vb = mps_add(
            mps_body_row(bodies, ib, 0u),
            mps_cross(mps_body_row(bodies, ib, 1u), arm_b));
        /* `vn + bias` is the excess closing speed: zero for a touching point and
         * `dist / dt`-limited for a speculative one (see the CPU reference). */
        const float vn = mps_dot(normal, mps_sub(vb, va)) + bias;

        /* Drive the excess closing speed to zero, and clamp the accumulated
         * impulse at zero so the sweep cannot add energy. `omega` under-relaxes
         * the step, which keeps a Jacobi sweep over a tall stack from
         * overshooting its own contacts. */
        const float lambda = impulses[p * 4u];
        float next = lambda - omega * effective_inv_mass * vn;
        if (next < 0.0f) {
            next = 0.0f;
        }
        mps_store(impulses, p, mps_make(next, next - lambda, 0.0f), 0.0f);
    }
}

/* Pass B: reduce every point's delta onto its bodies, in CSR order. */
extern "C" __global__ __aicore__ void mps_rigid_scatter_bodies(
    const uint32_t body_count,
    GM_ADDR body_rows,
    GM_ADDR point_geo,
    GM_ADDR point_impulse,
    GM_ADDR csr_offsets,
    GM_ADDR csr_entries) {
    __gm__ float *bodies = reinterpret_cast<__gm__ float *>(body_rows);
    __gm__ float *geometry = reinterpret_cast<__gm__ float *>(point_geo);
    __gm__ float *impulses = reinterpret_cast<__gm__ float *>(point_impulse);
    __gm__ uint32_t *offsets = reinterpret_cast<__gm__ uint32_t *>(csr_offsets);
    __gm__ uint32_t *entries = reinterpret_cast<__gm__ uint32_t *>(csr_entries);

    const uint32_t block = static_cast<uint32_t>(GetBlockIdx());
    const uint32_t blocks = static_cast<uint32_t>(GetBlockNum());
    for (uint32_t b = block; b < body_count; b += blocks) {
        MpsVec3 linear = mps_body_row(bodies, b, 0u);
        MpsVec3 angular = mps_body_row(bodies, b, 1u);
        const MpsVec3 inverse_mass = mps_body_row(bodies, b, 2u);

        const uint32_t start = offsets[b];
        const uint32_t end = offsets[b + 1u];
        for (uint32_t e = start; e < end; e += 1u) {
            const uint32_t p = entries[2u * e];
            const uint32_t side = entries[2u * e + 1u];
            const float delta = impulses[p * 4u + 1u];
            const MpsVec3 normal = mps_point_row(geometry, p, 0u);
            const MpsVec3 impulse = mps_scale(normal, delta);
            if (side == 1u) {
                const MpsVec3 arm = mps_point_row(geometry, p, 2u);
                linear = mps_add(linear, mps_mul(impulse, inverse_mass));
                angular = mps_add(
                    angular,
                    mps_mul_inv_inertia(bodies, b, mps_cross(arm, impulse)));
            } else {
                const MpsVec3 arm = mps_point_row(geometry, p, 1u);
                linear = mps_sub(linear, mps_mul(impulse, inverse_mass));
                angular = mps_sub(
                    angular,
                    mps_mul_inv_inertia(bodies, b, mps_cross(arm, impulse)));
            }
        }

        mps_store(bodies, b * MPS_BODY_STRIDE, linear, 0.0f);
        mps_store(bodies, b * MPS_BODY_STRIDE + 1u, angular, 0.0f);
    }
}
