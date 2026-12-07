/*
 * The soft-body strain limiter: two passes, launched alternately `iterations`
 * times on one stream.
 *
 * Each entry point mirrors one compute pass of the wgpu backend, which is the
 * specification for this file (crates/mps-wgpu/src/soft_kernel.rs):
 *
 *   mps_soft_measure_edges      - `measure_edges`: one edge per lane. It reads the
 *                                 frozen position snapshot, so the sweep is
 *                                 order-independent, and writes the direction
 *                                 `a -> b` plus, when the edge is stretched past
 *                                 the limit, how much of it has to be folded back.
 *   mps_soft_project_particles  - `project_particles`: one particle per lane. It
 *                                 reduces its incident edges in ascending edge
 *                                 order (the incidence table is built in edge
 *                                 order) and takes one under-relaxed step.
 *
 * Layouts are the ABI's: `positions` is `particle_count * vec4` as `(x, y, z, 0)`,
 * `inv_mass` is `particle_count` reals, `edge_ends` is `edge_count * 2` words,
 * `edge_rest` is `edge_count` reals, `incidence_starts` is `particle_count + 1`
 * words and `incidence_entries` is the CSR list. `edge_dir` (one `vec4` per edge)
 * and `edge_excess` (one real per edge) are this stage's own scratch.
 *
 * Determinism: the Jacobi measure reads positions nobody writes in that pass, and
 * the projection accumulates in incidence order, so no lane races another and
 * every sum happens in the CPU reference's order.
 *
 * This file could not be compiled where this crate was written (no CANN toolkit
 * there). It is deliberately the smallest thing a CANN machine has to fix up: one
 * statement per line of the WGSL, every parameter an argument, no globals, no
 * allocation and no header of our own.
 */

#include "kernel_operator.h"

using namespace AscendC;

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

__aicore__ inline MpsVec3 mps_row(__gm__ float *rows, uint32_t index) {
    return mps_make(rows[index * 4u], rows[index * 4u + 1u], rows[index * 4u + 2u]);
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

__aicore__ inline MpsVec3 mps_scale(MpsVec3 a, float s) {
    return mps_make(a.x * s, a.y * s, a.z * s);
}

__aicore__ inline float mps_dot(MpsVec3 a, MpsVec3 b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

/* Pass A: one edge per lane, measured from the frozen position snapshot. */
extern "C" __global__ __aicore__ void mps_soft_measure_edges(
    const uint32_t edge_count,
    const float limit,
    GM_ADDR positions,
    GM_ADDR edge_ends,
    GM_ADDR edge_rest,
    GM_ADDR edge_dir,
    GM_ADDR edge_excess) {
    __gm__ float *pos = reinterpret_cast<__gm__ float *>(positions);
    __gm__ uint32_t *ends = reinterpret_cast<__gm__ uint32_t *>(edge_ends);
    __gm__ float *rest = reinterpret_cast<__gm__ float *>(edge_rest);
    __gm__ float *directions = reinterpret_cast<__gm__ float *>(edge_dir);
    __gm__ float *excesses = reinterpret_cast<__gm__ float *>(edge_excess);

    const uint32_t block = static_cast<uint32_t>(GetBlockIdx());
    const uint32_t blocks = static_cast<uint32_t>(GetBlockNum());
    for (uint32_t e = block; e < edge_count; e += blocks) {
        const uint32_t a = ends[2u * e];
        const uint32_t b = ends[2u * e + 1u];
        const MpsVec3 d = mps_sub(mps_row(pos, b), mps_row(pos, a));
        const float length = sqrtf(mps_dot(d, d));
        const float rest_length = rest[e] > 1.0e-9f ? rest[e] : 1.0e-9f;
        MpsVec3 direction = mps_make(0.0f, 0.0f, 0.0f);
        float excess = 0.0f;
        if (length > 1.0e-9f) {
            direction = mps_make(d.x / length, d.y / length, d.z / length);
            /* `strain = length / rest - 1`; the excess is measured against
             * `rest * (1 + limit)`, so a compressed or a tension-only edge
             * produces none. */
            const float strain = length / rest_length - 1.0f;
            if (strain > limit) {
                excess = length - rest_length - rest_length * limit;
            }
        }
        mps_store(directions, e, direction, 0.0f);
        excesses[e] = excess;
    }
}

/* Pass B: one particle per lane, reducing its incident edges in ascending order
 * and taking one under-relaxed step. */
extern "C" __global__ __aicore__ void mps_soft_project_particles(
    const uint32_t particle_count,
    const float omega,
    GM_ADDR positions,
    GM_ADDR inv_mass,
    GM_ADDR edge_ends,
    GM_ADDR incidence_starts,
    GM_ADDR incidence_entries,
    GM_ADDR edge_dir,
    GM_ADDR edge_excess) {
    __gm__ float *pos = reinterpret_cast<__gm__ float *>(positions);
    __gm__ float *masses = reinterpret_cast<__gm__ float *>(inv_mass);
    __gm__ uint32_t *ends = reinterpret_cast<__gm__ uint32_t *>(edge_ends);
    __gm__ uint32_t *starts = reinterpret_cast<__gm__ uint32_t *>(incidence_starts);
    __gm__ uint32_t *entries = reinterpret_cast<__gm__ uint32_t *>(incidence_entries);
    __gm__ float *directions = reinterpret_cast<__gm__ float *>(edge_dir);
    __gm__ float *excesses = reinterpret_cast<__gm__ float *>(edge_excess);

    const uint32_t block = static_cast<uint32_t>(GetBlockIdx());
    const uint32_t blocks = static_cast<uint32_t>(GetBlockNum());
    for (uint32_t i = block; i < particle_count; i += blocks) {
        const float inverse = masses[i];
        if (inverse <= 0.0f) {
            continue;
        }
        const uint32_t first = starts[i];
        const uint32_t last = starts[i + 1u];
        if (last <= first) {
            continue;
        }
        MpsVec3 delta = mps_make(0.0f, 0.0f, 0.0f);
        for (uint32_t k = first; k < last; k += 1u) {
            const uint32_t e = entries[k];
            const float excess = excesses[e];
            if (excess <= 0.0f) {
                continue;
            }
            const uint32_t a = ends[2u * e];
            const uint32_t b = ends[2u * e + 1u];
            const float mass_a = masses[a];
            const float mass_b = masses[b];
            const float total = mass_a + mass_b;
            if (total <= 0.0f) {
                continue;
            }
            const float share = excess / total;
            const MpsVec3 direction = mps_row(directions, e);
            if (a == i) {
                delta = mps_add(delta, mps_scale(direction, share * mass_a));
            } else {
                delta = mps_sub(delta, mps_scale(direction, share * mass_b));
            }
        }
        const float degree = static_cast<float>(last - first);
        const float relax = omega / degree;
        const MpsVec3 moved = mps_add(mps_row(pos, i), mps_scale(delta, relax));
        mps_store(pos, i, moved, 0.0f);
    }
}
