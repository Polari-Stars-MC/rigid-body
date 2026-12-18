/*
 * The soft-body strain limiter: two passes, launched alternately `iterations`
 * times on one stream, in three-limb f64.
 *
 * Each entry point mirrors one compute pass of the Vulkan backend, which is the
 * specification for this file (crates/mps-vulkan/src/kernels.rs):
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
 * # The f64 contract on an f32 device
 *
 * The ABI is version 2 and carries `f64`; an Ascend NPU has only `f32`. Every
 * real therefore arrives as three `f32` limb planes and every scalar parameter as
 * its three limbs. `tf64.c` is the C transliteration of `crates/mps-emu64`, and
 * the Rust reference there is authoritative: a `tf64` is `hi + mid + lo`, so one
 * "scalar" of the original file is nine bytes of registers. Every array the ABI
 * describes as one `f64` pointer is three `GM_ADDR`s here, most significant limb
 * first. The integer tables (`edge_ends`, `incidence_starts`,
 * `incidence_entries`) cross unchanged.
 *
 * `edge_dir` (one `vec4` per edge) and `edge_excess` (one real per edge) are this
 * stage's own scratch, so they are limb planes too: the measure pass writes them
 * as limbs and the project pass reads them back.
 *
 * # Determinism
 *
 * The Jacobi measure reads positions nobody writes in that pass, and the
 * projection accumulates in incidence order, so no lane races another and every
 * sum happens in the CPU reference's order.
 *
 * This file could not be compiled where this crate was written (no CANN toolkit
 * there). It is deliberately the smallest thing a CANN machine has to fix up: one
 * statement per line of the original scalar kernel, every parameter an argument,
 * no globals, no allocation and no header of our own besides the limb primitives.
 */

#include "kernel_operator.h"

#include "tf64.c"

using namespace AscendC;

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

/* Pass A: one edge per lane, measured from the frozen position snapshot. */
extern "C" __global__ __aicore__ void mps_soft_measure_edges(
    const uint32_t edge_count,
    const float limit_hi,
    const float limit_mid,
    const float limit_lo,
    GM_ADDR positions_hi,
    GM_ADDR positions_mid,
    GM_ADDR positions_lo,
    GM_ADDR edge_ends,
    GM_ADDR edge_rest_hi,
    GM_ADDR edge_rest_mid,
    GM_ADDR edge_rest_lo,
    GM_ADDR edge_dir_hi,
    GM_ADDR edge_dir_mid,
    GM_ADDR edge_dir_lo,
    GM_ADDR edge_excess_hi,
    GM_ADDR edge_excess_mid,
    GM_ADDR edge_excess_lo) {
    __gm__ float *pos_hi = reinterpret_cast<__gm__ float *>(positions_hi);
    __gm__ float *pos_mid = reinterpret_cast<__gm__ float *>(positions_mid);
    __gm__ float *pos_lo = reinterpret_cast<__gm__ float *>(positions_lo);
    __gm__ uint32_t *ends = reinterpret_cast<__gm__ uint32_t *>(edge_ends);
    __gm__ float *rest_hi = reinterpret_cast<__gm__ float *>(edge_rest_hi);
    __gm__ float *rest_mid = reinterpret_cast<__gm__ float *>(edge_rest_mid);
    __gm__ float *rest_lo = reinterpret_cast<__gm__ float *>(edge_rest_lo);
    __gm__ float *direction_hi = reinterpret_cast<__gm__ float *>(edge_dir_hi);
    __gm__ float *direction_mid = reinterpret_cast<__gm__ float *>(edge_dir_mid);
    __gm__ float *direction_lo = reinterpret_cast<__gm__ float *>(edge_dir_lo);
    __gm__ float *excess_hi = reinterpret_cast<__gm__ float *>(edge_excess_hi);
    __gm__ float *excess_mid = reinterpret_cast<__gm__ float *>(edge_excess_mid);
    __gm__ float *excess_lo = reinterpret_cast<__gm__ float *>(edge_excess_lo);

    const tf64 limit = t_make(limit_hi, limit_mid, limit_lo);
    const tf64 floor = t_from_float(1.0e-9f);
    const tf64 one = t_from_float(1.0f);
    const uint32_t block = static_cast<uint32_t>(GetBlockIdx());
    const uint32_t blocks = static_cast<uint32_t>(GetBlockNum());
    for (uint32_t e = block; e < edge_count; e += blocks) {
        const uint32_t a = ends[2u * e];
        const uint32_t b = ends[2u * e + 1u];
        const Tf3 d = t3_sub(
            t3_row(pos_hi, pos_mid, pos_lo, b),
            t3_row(pos_hi, pos_mid, pos_lo, a));
        const tf64 length = tsqrt(t3_dot(d, d));
        const tf64 rest = t_make(rest_hi[e], rest_mid[e], rest_lo[e]);
        const tf64 rest_length = tgt(rest, floor) ? rest : floor;
        Tf3 direction = t3_make(t_zero(), t_zero(), t_zero());
        tf64 excess = t_zero();
        if (tgt(length, floor)) {
            direction = t3_make(
                tdiv(d.x, length), tdiv(d.y, length), tdiv(d.z, length));
            /* `strain = length / rest - 1`; the excess is measured against
             * `rest * (1 + limit)`, so a compressed or a tension-only edge
             * produces none. */
            const tf64 strain = tsub(tdiv(length, rest_length), one);
            if (tgt(strain, limit)) {
                excess = tsub(tsub(length, rest_length), tmul(rest_length, limit));
            }
        }
        t3_store(direction_hi, direction_mid, direction_lo, e, direction, t_zero());
        excess_hi[e] = excess.hi;
        excess_mid[e] = excess.mid;
        excess_lo[e] = excess.lo;
    }
}

/* Pass B: one particle per lane, reducing its incident edges in ascending order
 * and taking one under-relaxed step. */
extern "C" __global__ __aicore__ void mps_soft_project_particles(
    const uint32_t particle_count,
    const float omega_hi,
    const float omega_mid,
    const float omega_lo,
    GM_ADDR positions_hi,
    GM_ADDR positions_mid,
    GM_ADDR positions_lo,
    GM_ADDR inv_mass_hi,
    GM_ADDR inv_mass_mid,
    GM_ADDR inv_mass_lo,
    GM_ADDR edge_ends,
    GM_ADDR incidence_starts,
    GM_ADDR incidence_entries,
    GM_ADDR edge_dir_hi,
    GM_ADDR edge_dir_mid,
    GM_ADDR edge_dir_lo,
    GM_ADDR edge_excess_hi,
    GM_ADDR edge_excess_mid,
    GM_ADDR edge_excess_lo) {
    __gm__ float *pos_hi = reinterpret_cast<__gm__ float *>(positions_hi);
    __gm__ float *pos_mid = reinterpret_cast<__gm__ float *>(positions_mid);
    __gm__ float *pos_lo = reinterpret_cast<__gm__ float *>(positions_lo);
    __gm__ float *mass_hi = reinterpret_cast<__gm__ float *>(inv_mass_hi);
    __gm__ float *mass_mid = reinterpret_cast<__gm__ float *>(inv_mass_mid);
    __gm__ float *mass_lo = reinterpret_cast<__gm__ float *>(inv_mass_lo);
    __gm__ uint32_t *ends = reinterpret_cast<__gm__ uint32_t *>(edge_ends);
    __gm__ uint32_t *starts = reinterpret_cast<__gm__ uint32_t *>(incidence_starts);
    __gm__ uint32_t *entries = reinterpret_cast<__gm__ uint32_t *>(incidence_entries);
    __gm__ float *direction_hi = reinterpret_cast<__gm__ float *>(edge_dir_hi);
    __gm__ float *direction_mid = reinterpret_cast<__gm__ float *>(edge_dir_mid);
    __gm__ float *direction_lo = reinterpret_cast<__gm__ float *>(edge_dir_lo);
    __gm__ float *excess_hi = reinterpret_cast<__gm__ float *>(edge_excess_hi);
    __gm__ float *excess_mid = reinterpret_cast<__gm__ float *>(edge_excess_mid);
    __gm__ float *excess_lo = reinterpret_cast<__gm__ float *>(edge_excess_lo);

    const tf64 omega = t_make(omega_hi, omega_mid, omega_lo);
    const uint32_t block = static_cast<uint32_t>(GetBlockIdx());
    const uint32_t blocks = static_cast<uint32_t>(GetBlockNum());
    for (uint32_t i = block; i < particle_count; i += blocks) {
        const tf64 inverse = t_make(mass_hi[i], mass_mid[i], mass_lo[i]);
        if (tle(inverse, t_zero())) {
            continue;
        }
        const uint32_t first = starts[i];
        const uint32_t last = starts[i + 1u];
        if (last <= first) {
            continue;
        }
        Tf3 delta = t3_make(t_zero(), t_zero(), t_zero());
        for (uint32_t k = first; k < last; k += 1u) {
            const uint32_t e = entries[k];
            const tf64 excess = t_make(excess_hi[e], excess_mid[e], excess_lo[e]);
            if (tle(excess, t_zero())) {
                continue;
            }
            const uint32_t a = ends[2u * e];
            const uint32_t b = ends[2u * e + 1u];
            const tf64 mass_a = t_make(mass_hi[a], mass_mid[a], mass_lo[a]);
            const tf64 mass_b = t_make(mass_hi[b], mass_mid[b], mass_lo[b]);
            const tf64 total = tadd(mass_a, mass_b);
            if (tle(total, t_zero())) {
                continue;
            }
            const tf64 share = tdiv(excess, total);
            const Tf3 direction =
                t3_row(direction_hi, direction_mid, direction_lo, e);
            if (a == i) {
                delta = t3_add(delta, t3_scale(direction, tmul(share, mass_a)));
            } else {
                delta = t3_sub(delta, t3_scale(direction, tmul(share, mass_b)));
            }
        }
        const tf64 degree = t_from_float(static_cast<float>(last - first));
        const tf64 relax = tdiv(omega, degree);
        const Tf3 moved = t3_add(
            t3_row(pos_hi, pos_mid, pos_lo, i), t3_scale(delta, relax));
        t3_store(pos_hi, pos_mid, pos_lo, i, moved, t_zero());
    }
}
