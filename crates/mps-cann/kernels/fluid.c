/*
 * The fluid pair stage: three passes over one step's buffers.
 *
 * Each entry point mirrors one compute pass of the wgpu backend, which is the
 * specification for this file:
 *
 *   mps_fluid_gather  - GATHER_WGSL  (crates/mps-wgpu/src/fluid_kernel.rs):
 *                       reserve one neighbour bucket per particle, walk its
 *                       27-cell neighbourhood, keep the slots j != i with
 *                       d^2 < h^2, then insertion-sort the bucket ascending by
 *                       particle slot so the two read passes accumulate in the
 *                       canonical order.
 *   mps_fluid_density - DENSITY_WGSL: the poly6 density sum, the self term first,
 *                       then the equation of state.
 *   mps_fluid_force   - FORCE_WGSL:   the spiky pressure gradient, the viscosity
 *                       Laplacian and the neighbour centroid.
 *
 * Layouts are the ABI's (`crates/mps-gpu-abi/src/lib.rs`): `pos_mass` is
 * `count * vec4` as `(x, y, z, mass)`, `vel` is `count * vec4`, `rho_pres` is
 * `count * vec4` as `(rho, pressure, 0, 0)`, the output is three `vec4` rows per
 * particle, `cells` is `count * 28` words with MPS_EMPTY_SLOT for an empty cell,
 * and a particle's bucket lives in `neighbors[offsets[i] .. offsets[i + 1]]` with
 * `bucket_len[i]` entries - the reservation is the gather's write clamp, not the
 * length the read passes walk.
 *
 * Determinism: no atomics, one particle per lane, and the bucket is sorted before
 * anything is accumulated, so a lane never races another and every sum happens in
 * the CPU reference's order.
 *
 * This file could not be compiled where this crate was written (no CANN toolkit
 * there). It is deliberately the smallest thing a CANN machine has to fix up: the
 * arithmetic is one statement per line of the WGSL, every parameter is an
 * argument, and there are no globals, no allocation and no header of our own.
 */

#include "kernel_operator.h"

using namespace AscendC;

#define MPS_NEIGHBOR_CELLS 27u
#define MPS_CELLS_STRIDE 28u
#define MPS_EMPTY_SLOT 0xFFFFFFFFu
#define MPS_OUT_ROWS 3u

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

/* The `w` lane of row `index`, which is the mass for `pos_mass`. */
__aicore__ inline float mps_lane_w(__gm__ float *rows, uint32_t index) {
    return rows[index * 4u + 3u];
}

/* Write a three-lane quantity plus its `w` lane into row `index`. */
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

/* The deterministic separation axis of a coincident pair, mirroring the CPU
 * reference: `(i + j) % 3` selects the axis and the sign is negative. */
__aicore__ inline MpsVec3 mps_coincident_axis(uint32_t i, uint32_t j) {
    const uint32_t selector = (i + j) % 3u;
    if (selector == 0u) {
        return mps_make(-1.0f, 0.0f, 0.0f);
    }
    if (selector == 1u) {
        return mps_make(0.0f, -1.0f, 0.0f);
    }
    return mps_make(0.0f, 0.0f, -1.0f);
}

/*
 * Pass 1: reserve and fill one neighbour bucket per particle.
 *
 * Each particle owns the slot range `offsets[i] .. offsets[i + 1]` the host
 * reserved, so no atomic is needed: the write target is known before the lane
 * starts.
 */
extern "C" __global__ __aicore__ void mps_fluid_gather(
    const uint32_t count,
    const float h2,
    GM_ADDR pos_mass,
    GM_ADDR cells,
    GM_ADDR offsets,
    GM_ADDR neighbors,
    GM_ADDR cell_starts,
    GM_ADDR bucket_len) {
    __gm__ float *pos = reinterpret_cast<__gm__ float *>(pos_mass);
    __gm__ uint32_t *cell_table = reinterpret_cast<__gm__ uint32_t *>(cells);
    __gm__ uint32_t *slot_start = reinterpret_cast<__gm__ uint32_t *>(offsets);
    __gm__ uint32_t *bucket = reinterpret_cast<__gm__ uint32_t *>(neighbors);
    __gm__ uint32_t *cell_begin = reinterpret_cast<__gm__ uint32_t *>(cell_starts);
    __gm__ uint32_t *bucket_length = reinterpret_cast<__gm__ uint32_t *>(bucket_len);

    const uint32_t block = static_cast<uint32_t>(GetBlockIdx());
    const uint32_t blocks = static_cast<uint32_t>(GetBlockNum());
    for (uint32_t i = block; i < count; i += blocks) {
        const MpsVec3 pi = mps_row(pos, i);
        const uint32_t base = i * MPS_CELLS_STRIDE;
        const uint32_t begin = slot_start[i];
        /* The reservation `offsets[i + 1] - offsets[i]` is the exact number of
         * slots the host counted for this particle, and `neighbors` holds exactly
         * `offsets[count]` words. A write past the reservation would either land
         * in the slots of the next particle - every lane owns an adjacent range,
         * so that is a race, not a cosmetic error - or run past the end of the
         * buffer when `i` is the last particle. A surplus entry therefore means
         * the host's cell table and this distance test disagree; it is dropped
         * instead of written, and `bucket_len` stays the number of entries the
         * read passes see. */
        const uint32_t capacity = slot_start[i + 1u] - begin;
        uint32_t found = 0u;
        /* The host pre-expands the 27-cell neighbourhood into `cells`, with
         * MPS_EMPTY_SLOT marking an out-of-range or empty cell. */
        for (uint32_t c = 0u; c < MPS_NEIGHBOR_CELLS; c += 1u) {
            const uint32_t slot = cell_table[base + c];
            if (slot == MPS_EMPTY_SLOT) {
                continue;
            }
            const uint32_t start = cell_begin[slot];
            const uint32_t end = cell_begin[slot + 1u];
            for (uint32_t j = start; j < end; j += 1u) {
                if (j == i) {
                    continue;
                }
                const MpsVec3 d = mps_sub(pi, mps_row(pos, j));
                if (mps_dot(d, d) < h2) {
                    if (found >= capacity) {
                        continue;
                    }
                    bucket[begin + found] = j;
                    found += 1u;
                }
            }
        }
        /* Insertion sort, ascending: the canonical order of the CPU reference. */
        for (uint32_t a = 1u; a < found; a += 1u) {
            const uint32_t value = bucket[begin + a];
            uint32_t b = a;
            while (b > 0u && bucket[begin + b - 1u] > value) {
                bucket[begin + b] = bucket[begin + b - 1u];
                b -= 1u;
            }
            bucket[begin + b] = value;
        }
        bucket_length[i] = found;
    }
}

/* Pass 2: the poly6 density sum, then the equation of state. */
extern "C" __global__ __aicore__ void mps_fluid_density(
    const uint32_t count,
    const float h2,
    const float poly6_k,
    const float gas_constant,
    const float rest_density,
    GM_ADDR pos_mass,
    GM_ADDR offsets,
    GM_ADDR neighbors,
    GM_ADDR rho_pres,
    GM_ADDR bucket_len) {
    __gm__ float *pos = reinterpret_cast<__gm__ float *>(pos_mass);
    __gm__ uint32_t *slot_start = reinterpret_cast<__gm__ uint32_t *>(offsets);
    __gm__ uint32_t *bucket = reinterpret_cast<__gm__ uint32_t *>(neighbors);
    __gm__ float *density_out = reinterpret_cast<__gm__ float *>(rho_pres);
    __gm__ uint32_t *bucket_length = reinterpret_cast<__gm__ uint32_t *>(bucket_len);

    const uint32_t block = static_cast<uint32_t>(GetBlockIdx());
    const uint32_t blocks = static_cast<uint32_t>(GetBlockNum());
    for (uint32_t i = block; i < count; i += blocks) {
        const MpsVec3 pi = mps_row(pos, i);
        const float mi = mps_lane_w(pos, i);
        /* The self term `W(0) * m_i`, with `W(0) = poly6_k * h^6`. */
        float rho = poly6_k * h2 * h2 * h2 * mi;
        const uint32_t begin = slot_start[i];
        const uint32_t end = begin + bucket_length[i];
        for (uint32_t k = begin; k < end; k += 1u) {
            const uint32_t j = bucket[k];
            const MpsVec3 d = mps_sub(pi, mps_row(pos, j));
            const float d2 = mps_dot(d, d);
            if (d2 < h2) {
                const float diff = h2 - d2;
                rho = rho + mps_lane_w(pos, j) * (poly6_k * diff * diff * diff);
            }
        }
        if (rho < 1e-9f) {
            rho = 1e-9f;
        }
        const float scaled = gas_constant * (rho - rest_density);
        const float pressure = scaled > 0.0f ? scaled : 0.0f;
        mps_store(density_out, i, mps_make(rho, pressure, 0.0f), 0.0f);
    }
}

/* Pass 3: the pressure gradient, the viscosity Laplacian and the centroid. */
extern "C" __global__ __aicore__ void mps_fluid_force(
    const uint32_t count,
    const float h,
    const float h2,
    const float spiky_k,
    const float visc_k,
    const float coincident_epsilon,
    GM_ADDR pos_mass,
    GM_ADDR vel,
    GM_ADDR rho_pres,
    GM_ADDR offsets,
    GM_ADDR neighbors,
    GM_ADDR bucket_len,
    GM_ADDR out) {
    __gm__ float *pos = reinterpret_cast<__gm__ float *>(pos_mass);
    __gm__ float *velocity = reinterpret_cast<__gm__ float *>(vel);
    __gm__ float *density = reinterpret_cast<__gm__ float *>(rho_pres);
    __gm__ uint32_t *slot_start = reinterpret_cast<__gm__ uint32_t *>(offsets);
    __gm__ uint32_t *bucket = reinterpret_cast<__gm__ uint32_t *>(neighbors);
    __gm__ uint32_t *bucket_length = reinterpret_cast<__gm__ uint32_t *>(bucket_len);
    __gm__ float *rows = reinterpret_cast<__gm__ float *>(out);

    const uint32_t block = static_cast<uint32_t>(GetBlockIdx());
    const uint32_t blocks = static_cast<uint32_t>(GetBlockNum());
    for (uint32_t i = block; i < count; i += blocks) {
        const MpsVec3 pi = mps_row(pos, i);
        const MpsVec3 vi = mps_row(velocity, i);
        const float rho_i = density[i * 4u];
        const float p_i = density[i * 4u + 1u];
        const float p_over_rho_i2 = p_i / (rho_i * rho_i);

        MpsVec3 pressure = mps_make(0.0f, 0.0f, 0.0f);
        MpsVec3 viscosity = mps_make(0.0f, 0.0f, 0.0f);
        MpsVec3 centroid = mps_make(0.0f, 0.0f, 0.0f);
        float neighbors_found = 0.0f;

        const uint32_t begin = slot_start[i];
        const uint32_t end = begin + bucket_length[i];
        for (uint32_t k = begin; k < end; k += 1u) {
            const uint32_t j = bucket[k];
            const MpsVec3 pj = mps_row(pos, j);
            const MpsVec3 rij = mps_sub(pi, pj);
            const float d2 = mps_dot(rij, rij);
            if (d2 >= h2) {
                continue;
            }
            const float mj = mps_lane_w(pos, j);
            const float rho_j = density[j * 4u];
            const float p_j = density[j * 4u + 1u];
            const float p_over_rho_j2 = p_j / (rho_j * rho_j);

            /* Spiky gradient, pointing from j to i. */
            MpsVec3 grad;
            if (d2 <= coincident_epsilon) {
                const float fallback = spiky_k * (h - 1e-9f) * (h - 1e-9f);
                grad = mps_scale(mps_coincident_axis(i, j), fallback);
            } else {
                const float d = sqrtf(d2);
                const float diff = h - d;
                grad = mps_scale(rij, -spiky_k * diff * diff / d);
            }
            pressure = mps_add(pressure, mps_scale(grad, mj * (p_over_rho_i2 + p_over_rho_j2)));

            /* Viscosity Laplacian `45/(pi h^6) (h - d)`; the grouping
             * `((m_j * dv) / rho_j) * lap` is the reference's, not a reassociated
             * one. */
            const float lap = (h - sqrtf(d2)) * visc_k;
            const MpsVec3 dv = mps_sub(mps_row(velocity, j), vi);
            viscosity = mps_add(
                viscosity,
                mps_make(mj * dv.x / rho_j * lap, mj * dv.y / rho_j * lap, mj * dv.z / rho_j * lap));

            centroid = mps_add(centroid, pj);
            neighbors_found = neighbors_found + 1.0f;
        }

        const uint32_t base = i * MPS_OUT_ROWS;
        mps_store(rows, base, pressure, neighbors_found);
        mps_store(rows, base + 1u, viscosity, 0.0f);
        mps_store(rows, base + 2u, centroid, 0.0f);
    }
}
