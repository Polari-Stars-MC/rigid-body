/*
 * The fluid pair stage: three passes over one step's buffers, in three-limb f64.
 *
 * Each entry point mirrors one compute pass of the Vulkan backend, which is the
 * specification for this file:
 *
 *   mps_fluid_gather  - `GATHER_WGSL`  (crates/mps-vulkan/src/kernels.rs):
 *                       reserve one neighbour bucket per particle, walk its
 *                       27-cell neighbourhood, keep the slots j != i with
 *                       d^2 < h^2, then insertion-sort the bucket ascending by
 *                       particle slot so the two read passes accumulate in the
 *                       canonical order.
 *   mps_fluid_density - `DENSITY_WGSL`: the poly6 density sum, the self term
 *                       first, then the equation of state.
 *   mps_fluid_force   - `FORCE_WGSL`:   the spiky pressure gradient, the
 *                       viscosity Laplacian and the neighbour centroid.
 *
 * # The f64 contract on an f32 device
 *
 * The ABI is version 2 and carries `f64`, and an Ascend NPU has only `f32`. Every
 * real therefore arrives as three `f32` limb planes - the host splits each `f64`
 * with `mps_emu64::split` and uploads the planes - and every scalar parameter
 * arrives as its three limbs. `tf64.c` is the C transliteration of
 * `crates/mps-emu64`: it is the same algorithm, operation for operation, and the
 * Rust reference is authoritative. A `tf64` below is `hi + mid + lo`, so one
 * "scalar" of the original file is nine bytes of registers.
 *
 * Every array that the ABI describes as one `f64` pointer is therefore three
 * `GM_ADDR`s here, most significant limb first; the integer tables (`cells`,
 * `offsets`, `cell_starts`, `neighbors`, `bucket_len`) cross unchanged.
 *
 * # Determinism
 *
 * The three properties of the reference hold unchanged:
 *
 * * no atomics - each particle owns the slot range `offsets[i]..offsets[i + 1]`
 *   the host reserved, so the write target is known before the lane starts;
 * * a canonical order - the bucket is sorted ascending before anything is summed,
 *   so every accumulation happens in the CPU reference's order;
 * * one particle per lane, so a neighbour never has two concurrent writers.
 *
 * The limb arithmetic is exact up to the reference's own renormalisation, so the
 * device result is the reference result rather than the reference rounded to f32.
 * The one thing this file cannot claim is bit-exactness with the CPU path: the
 * compiler decides when to contract `a * b + c`, which changes the last limb of a
 * sum. The parity tests compare within a relative tolerance.
 *
 * This file could not be compiled where this crate was written (no CANN
 * toolkit there). It is deliberately the smallest thing a CANN machine has to
 * fix up: the arithmetic is one statement per line of the original scalar
 * kernel, every parameter is an argument, and there are no globals, no
 * allocation and no header of our own besides the limb primitives.
 */

#include "kernel_operator.h"

#include "tf64.c"

using namespace AscendC;

#define MPS_NEIGHBOR_CELLS 27u
#define MPS_CELLS_STRIDE 28u
#define MPS_EMPTY_SLOT 0xFFFFFFFFu
#define MPS_OUT_ROWS 3u

/* Three limbs carried in registers. The device rows are `vec4`. */
struct Tf3 {
    tf64 x;
    tf64 y;
    tf64 z;
};

__aicore__ inline Tf3 t3_make(tf64 x, tf64 y, tf64 z) {
    Tf3 v;
    v.x = x;
    v.y = y;
    v.z = z;
    return v;
}

/* The `xyz` lanes of row `index`, one limb plane per component. */
__aicore__ inline Tf3 t3_row(
    __gm__ float *hi,
    __gm__ float *mid,
    __gm__ float *lo,
    uint32_t index) {
    return t3_make(
        t_make(hi[index * 4u], mid[index * 4u], lo[index * 4u]),
        t_make(hi[index * 4u + 1u], mid[index * 4u + 1u], lo[index * 4u + 1u]),
        t_make(hi[index * 4u + 2u], mid[index * 4u + 2u], lo[index * 4u + 2u]));
}

/* The `w` lane of row `index`, which is the mass for `pos_mass`. */
__aicore__ inline tf64 t3_lane_w(
    __gm__ float *hi,
    __gm__ float *mid,
    __gm__ float *lo,
    uint32_t index) {
    return t_make(hi[index * 4u + 3u], mid[index * 4u + 3u], lo[index * 4u + 3u]);
}

/* Write a three-lane quantity plus its `w` lane into row `index`. */
__aicore__ inline void t3_store(
    __gm__ float *hi,
    __gm__ float *mid,
    __gm__ float *lo,
    uint32_t index,
    Tf3 v,
    tf64 w) {
    hi[index * 4u] = v.x.hi;
    mid[index * 4u] = v.x.mid;
    lo[index * 4u] = v.x.lo;
    hi[index * 4u + 1u] = v.y.hi;
    mid[index * 4u + 1u] = v.y.mid;
    lo[index * 4u + 1u] = v.y.lo;
    hi[index * 4u + 2u] = v.z.hi;
    mid[index * 4u + 2u] = v.z.mid;
    lo[index * 4u + 2u] = v.z.lo;
    hi[index * 4u + 3u] = w.hi;
    mid[index * 4u + 3u] = w.mid;
    lo[index * 4u + 3u] = w.lo;
}

__aicore__ inline Tf3 t3_add(Tf3 a, Tf3 b) {
    return t3_make(tadd(a.x, b.x), tadd(a.y, b.y), tadd(a.z, b.z));
}

__aicore__ inline Tf3 t3_sub(Tf3 a, Tf3 b) {
    return t3_make(tsub(a.x, b.x), tsub(a.y, b.y), tsub(a.z, b.z));
}

__aicore__ inline Tf3 t3_scale(Tf3 a, tf64 s) {
    return t3_make(tmul(a.x, s), tmul(a.y, s), tmul(a.z, s));
}

/* `a.x * b.x + a.y * b.y + a.z * b.z`, left to right like the scalar original. */
__aicore__ inline tf64 t3_dot(Tf3 a, Tf3 b) {
    return tadd(tadd(tmul(a.x, b.x), tmul(a.y, b.y)), tmul(a.z, b.z));
}

/* The deterministic separation axis of a coincident pair, mirroring the CPU
 * reference: `(i + j) % 3` selects the axis and the sign is negative. */
__aicore__ inline Tf3 t3_coincident_axis(uint32_t i, uint32_t j) {
    const uint32_t selector = (i + j) % 3u;
    if (selector == 0u) {
        return t3_make(t_from_float(-1.0f), t_zero(), t_zero());
    }
    if (selector == 1u) {
        return t3_make(t_zero(), t_from_float(-1.0f), t_zero());
    }
    return t3_make(t_zero(), t_zero(), t_from_float(-1.0f));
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
    const float h2_hi,
    const float h2_mid,
    const float h2_lo,
    GM_ADDR pos_mass_hi,
    GM_ADDR pos_mass_mid,
    GM_ADDR pos_mass_lo,
    GM_ADDR cells,
    GM_ADDR offsets,
    GM_ADDR neighbors,
    GM_ADDR cell_starts,
    GM_ADDR bucket_len) {
    __gm__ float *pos_hi = reinterpret_cast<__gm__ float *>(pos_mass_hi);
    __gm__ float *pos_mid = reinterpret_cast<__gm__ float *>(pos_mass_mid);
    __gm__ float *pos_lo = reinterpret_cast<__gm__ float *>(pos_mass_lo);
    __gm__ uint32_t *cell_table = reinterpret_cast<__gm__ uint32_t *>(cells);
    __gm__ uint32_t *slot_start = reinterpret_cast<__gm__ uint32_t *>(offsets);
    __gm__ uint32_t *bucket = reinterpret_cast<__gm__ uint32_t *>(neighbors);
    __gm__ uint32_t *cell_begin = reinterpret_cast<__gm__ uint32_t *>(cell_starts);
    __gm__ uint32_t *bucket_length = reinterpret_cast<__gm__ uint32_t *>(bucket_len);

    const tf64 h2 = t_make(h2_hi, h2_mid, h2_lo);
    const uint32_t block = static_cast<uint32_t>(GetBlockIdx());
    const uint32_t blocks = static_cast<uint32_t>(GetBlockNum());
    for (uint32_t i = block; i < count; i += blocks) {
        const Tf3 pi = t3_row(pos_hi, pos_mid, pos_lo, i);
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
                const Tf3 d = t3_sub(pi, t3_row(pos_hi, pos_mid, pos_lo, j));
                if (tlt(t3_dot(d, d), h2)) {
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
    const float h2_hi,
    const float h2_mid,
    const float h2_lo,
    const float poly6_k_hi,
    const float poly6_k_mid,
    const float poly6_k_lo,
    const float gas_constant_hi,
    const float gas_constant_mid,
    const float gas_constant_lo,
    const float rest_density_hi,
    const float rest_density_mid,
    const float rest_density_lo,
    GM_ADDR pos_mass_hi,
    GM_ADDR pos_mass_mid,
    GM_ADDR pos_mass_lo,
    GM_ADDR offsets,
    GM_ADDR neighbors,
    GM_ADDR rho_pres_hi,
    GM_ADDR rho_pres_mid,
    GM_ADDR rho_pres_lo,
    GM_ADDR bucket_len) {
    __gm__ float *pos_hi = reinterpret_cast<__gm__ float *>(pos_mass_hi);
    __gm__ float *pos_mid = reinterpret_cast<__gm__ float *>(pos_mass_mid);
    __gm__ float *pos_lo = reinterpret_cast<__gm__ float *>(pos_mass_lo);
    __gm__ uint32_t *slot_start = reinterpret_cast<__gm__ uint32_t *>(offsets);
    __gm__ uint32_t *bucket = reinterpret_cast<__gm__ uint32_t *>(neighbors);
    __gm__ float *density_hi = reinterpret_cast<__gm__ float *>(rho_pres_hi);
    __gm__ float *density_mid = reinterpret_cast<__gm__ float *>(rho_pres_mid);
    __gm__ float *density_lo = reinterpret_cast<__gm__ float *>(rho_pres_lo);
    __gm__ uint32_t *bucket_length = reinterpret_cast<__gm__ uint32_t *>(bucket_len);

    const tf64 h2 = t_make(h2_hi, h2_mid, h2_lo);
    const tf64 poly6_k = t_make(poly6_k_hi, poly6_k_mid, poly6_k_lo);
    const tf64 gas_constant = t_make(gas_constant_hi, gas_constant_mid, gas_constant_lo);
    const tf64 rest_density = t_make(rest_density_hi, rest_density_mid, rest_density_lo);
    const tf64 floor = t_from_float(1.0e-9f);
    const uint32_t block = static_cast<uint32_t>(GetBlockIdx());
    const uint32_t blocks = static_cast<uint32_t>(GetBlockNum());
    for (uint32_t i = block; i < count; i += blocks) {
        const Tf3 pi = t3_row(pos_hi, pos_mid, pos_lo, i);
        const tf64 mi = t3_lane_w(pos_hi, pos_mid, pos_lo, i);
        /* The self term `W(0) * m_i`, with `W(0) = poly6_k * h^6`, multiplied in
         * the scalar original's order: (((poly6_k * h2) * h2) * h2) * mi. */
        tf64 rho = tmul(tmul(tmul(tmul(poly6_k, h2), h2), h2), mi);
        const uint32_t begin = slot_start[i];
        const uint32_t end = begin + bucket_length[i];
        for (uint32_t k = begin; k < end; k += 1u) {
            const uint32_t j = bucket[k];
            const Tf3 d = t3_sub(pi, t3_row(pos_hi, pos_mid, pos_lo, j));
            const tf64 d2 = t3_dot(d, d);
            if (tlt(d2, h2)) {
                const tf64 diff = tsub(h2, d2);
                const tf64 kernel = tmul(tmul(tmul(poly6_k, diff), diff), diff);
                rho = tadd(rho, tmul(t3_lane_w(pos_hi, pos_mid, pos_lo, j), kernel));
            }
        }
        if (tlt(rho, floor)) {
            rho = floor;
        }
        const tf64 scaled = tmul(gas_constant, tsub(rho, rest_density));
        const tf64 pressure = tgt(scaled, t_zero()) ? scaled : t_zero();
        t3_store(
            density_hi,
            density_mid,
            density_lo,
            i,
            t3_make(rho, pressure, t_zero()),
            t_zero());
    }
}

/* Pass 3: the pressure gradient, the viscosity Laplacian and the centroid. */
extern "C" __global__ __aicore__ void mps_fluid_force(
    const uint32_t count,
    const float h_hi,
    const float h_mid,
    const float h_lo,
    const float h2_hi,
    const float h2_mid,
    const float h2_lo,
    const float spiky_k_hi,
    const float spiky_k_mid,
    const float spiky_k_lo,
    const float visc_k_hi,
    const float visc_k_mid,
    const float visc_k_lo,
    const float coincident_epsilon_hi,
    const float coincident_epsilon_mid,
    const float coincident_epsilon_lo,
    GM_ADDR pos_mass_hi,
    GM_ADDR pos_mass_mid,
    GM_ADDR pos_mass_lo,
    GM_ADDR vel_hi,
    GM_ADDR vel_mid,
    GM_ADDR vel_lo,
    GM_ADDR rho_pres_hi,
    GM_ADDR rho_pres_mid,
    GM_ADDR rho_pres_lo,
    GM_ADDR offsets,
    GM_ADDR neighbors,
    GM_ADDR bucket_len,
    GM_ADDR out_hi,
    GM_ADDR out_mid,
    GM_ADDR out_lo) {
    __gm__ float *pos_hi = reinterpret_cast<__gm__ float *>(pos_mass_hi);
    __gm__ float *pos_mid = reinterpret_cast<__gm__ float *>(pos_mass_mid);
    __gm__ float *pos_lo = reinterpret_cast<__gm__ float *>(pos_mass_lo);
    __gm__ float *velocity_hi = reinterpret_cast<__gm__ float *>(vel_hi);
    __gm__ float *velocity_mid = reinterpret_cast<__gm__ float *>(vel_mid);
    __gm__ float *velocity_lo = reinterpret_cast<__gm__ float *>(vel_lo);
    __gm__ float *density_hi = reinterpret_cast<__gm__ float *>(rho_pres_hi);
    __gm__ float *density_mid = reinterpret_cast<__gm__ float *>(rho_pres_mid);
    __gm__ float *density_lo = reinterpret_cast<__gm__ float *>(rho_pres_lo);
    __gm__ uint32_t *slot_start = reinterpret_cast<__gm__ uint32_t *>(offsets);
    __gm__ uint32_t *bucket = reinterpret_cast<__gm__ uint32_t *>(neighbors);
    __gm__ uint32_t *bucket_length = reinterpret_cast<__gm__ uint32_t *>(bucket_len);
    __gm__ float *rows_hi = reinterpret_cast<__gm__ float *>(out_hi);
    __gm__ float *rows_mid = reinterpret_cast<__gm__ float *>(out_mid);
    __gm__ float *rows_lo = reinterpret_cast<__gm__ float *>(out_lo);

    const tf64 h = t_make(h_hi, h_mid, h_lo);
    const tf64 h2 = t_make(h2_hi, h2_mid, h2_lo);
    const tf64 spiky_k = t_make(spiky_k_hi, spiky_k_mid, spiky_k_lo);
    const tf64 visc_k = t_make(visc_k_hi, visc_k_mid, visc_k_lo);
    const tf64 coincident_epsilon =
        t_make(coincident_epsilon_hi, coincident_epsilon_mid, coincident_epsilon_lo);
    const tf64 flip = t_from_float(1.0e-9f);
    const tf64 one = t_from_float(1.0f);
    const uint32_t block = static_cast<uint32_t>(GetBlockIdx());
    const uint32_t blocks = static_cast<uint32_t>(GetBlockNum());
    for (uint32_t i = block; i < count; i += blocks) {
        const Tf3 pi = t3_row(pos_hi, pos_mid, pos_lo, i);
        const Tf3 vi = t3_row(velocity_hi, velocity_mid, velocity_lo, i);
        const tf64 rho_i = t_make(
            density_hi[i * 4u], density_mid[i * 4u], density_lo[i * 4u]);
        const tf64 p_i = t_make(
            density_hi[i * 4u + 1u], density_mid[i * 4u + 1u], density_lo[i * 4u + 1u]);
        const tf64 p_over_rho_i2 = tdiv(p_i, tmul(rho_i, rho_i));

        Tf3 pressure = t3_make(t_zero(), t_zero(), t_zero());
        Tf3 viscosity = t3_make(t_zero(), t_zero(), t_zero());
        Tf3 centroid = t3_make(t_zero(), t_zero(), t_zero());
        tf64 neighbors_found = t_zero();

        const uint32_t begin = slot_start[i];
        const uint32_t end = begin + bucket_length[i];
        for (uint32_t k = begin; k < end; k += 1u) {
            const uint32_t j = bucket[k];
            const Tf3 pj = t3_row(pos_hi, pos_mid, pos_lo, j);
            const Tf3 rij = t3_sub(pi, pj);
            const tf64 d2 = t3_dot(rij, rij);
            if (tge(d2, h2)) {
                continue;
            }
            const tf64 mj = t3_lane_w(pos_hi, pos_mid, pos_lo, j);
            const tf64 rho_j = t_make(
                density_hi[j * 4u], density_mid[j * 4u], density_lo[j * 4u]);
            const tf64 p_j = t_make(
                density_hi[j * 4u + 1u], density_mid[j * 4u + 1u], density_lo[j * 4u + 1u]);
            const tf64 p_over_rho_j2 = tdiv(p_j, tmul(rho_j, rho_j));

            /* Spiky gradient, pointing from j to i. */
            Tf3 grad;
            if (tle(d2, coincident_epsilon)) {
                const tf64 near = tsub(h, flip);
                const tf64 fallback = tmul(tmul(spiky_k, near), near);
                grad = t3_scale(t3_coincident_axis(i, j), fallback);
            } else {
                const tf64 d = tsqrt(d2);
                const tf64 diff = tsub(h, d);
                const tf64 scale =
                    tdiv(tmul(tmul(tneg(spiky_k), diff), diff), d);
                grad = t3_scale(rij, scale);
            }
            const tf64 pressure_scale = tmul(mj, tadd(p_over_rho_i2, p_over_rho_j2));
            pressure = t3_add(pressure, t3_scale(grad, pressure_scale));

            /* Viscosity Laplacian `45/(pi h^6) (h - d)`; the grouping
             * `((m_j * dv) / rho_j) * lap` is the reference's, not a reassociated
             * one. */
            const tf64 lap = tmul(tsub(h, tsqrt(d2)), visc_k);
            const Tf3 dv = t3_sub(t3_row(velocity_hi, velocity_mid, velocity_lo, j), vi);
            viscosity = t3_add(
                viscosity,
                t3_make(
                    tmul(tdiv(tmul(mj, dv.x), rho_j), lap),
                    tmul(tdiv(tmul(mj, dv.y), rho_j), lap),
                    tmul(tdiv(tmul(mj, dv.z), rho_j), lap)));

            centroid = t3_add(centroid, pj);
            neighbors_found = tadd(neighbors_found, one);
        }

        const uint32_t base = i * MPS_OUT_ROWS;
        t3_store(rows_hi, rows_mid, rows_lo, base, pressure, neighbors_found);
        t3_store(rows_hi, rows_mid, rows_lo, base + 1u, viscosity, t_zero());
        t3_store(rows_hi, rows_mid, rows_lo, base + 2u, centroid, t_zero());
    }
}
