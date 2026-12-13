// ── Particle clouds → volumetric scattering C ABI ───────────────────────────
//
// The formulas live in `mps_formula::tyndall_particles`; this file is responsible
// for **reading the particles from a WorldHandle** and then calling the formulas.
// That is the biggest difference from the tyndall wrappers in `emag.rs`: those are
// pure calculators, whereas these touch world state.
//
// ## Why a separate module
//
// The `emag.rs` documentation states explicitly "No WorldHandle / Rapier state is
// touched". Slipping particle-cloud reading entry points into `emag.rs` would break
// that promise, so they live in a separate `tyndall_scene.rs`.
//
// ## Two kinds of particle source
//
// Fluids (SPH) and granular bodies (DEM) have different particle structures, but the
// scattering integral only looks at **positions**, so both reading paths feed the
// same formula.

use crate::rapier::ffi::types::world_ref;

use crate::rapier::error::{
    ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER, clear_error, ffi_guard, set_error,
};
use crate::rapier::ffi::{Bool, Vec3, WorldHandle, vec3_finite, vec3_from_rapier};
/// Particle-cloud source.
pub const TYNDALL_SOURCE_FLUID: u32 = 0;
/// Granular (DEM) particle cloud.
pub const TYNDALL_SOURCE_GRANULAR: u32 = 1;

/// ABI version of the particle-cloud source encoding and its entry-point
/// layout.
///
/// This is a version number, **not** a count of the particle-cloud sources:
/// `0` is [`TYNDALL_SOURCE_FLUID`] and `1` is [`TYNDALL_SOURCE_GRANULAR`], and
/// the constant below is bumped only when that mapping, or the parameter layout
/// of the `*_from_world` entry points, changes.
#[unsafe(no_mangle)]
pub extern "C" fn tyndall_source_abi_version() -> u32 {
    ffi_guard(0, || 2)
}

/// Collect the particle positions of the given source into an internal buffer and return the particle count.
///
/// The return value is the **total particle count** (not the number copied) — matching the convention of `granular_read_particles` / `soft_body_read_*`: the caller first probes the total with `out == null`, then allocates as needed.
///
/// # Returns
/// The total particle count; a null world / unknown id → 0 with an error code set.
///
/// # Safety
/// `world` must be valid; `out` may be null (count only) or point to at least `capacity` `Vec3`s.
#[unsafe(no_mangle)]
pub extern "C" fn tyndall_collect_particles(
    world: *const WorldHandle,
    source: u32,
    id: u32,
    out: *mut Vec3,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let (_world_guard, world) =
            match unsafe { require_world(world, "tyndall_collect_particles") } {
                Ok(pair) => pair,
                Err(e) => return e.0 as u32,
            };
        let idx = id as usize;
        let cap = capacity as usize;

        match source {
            TYNDALL_SOURCE_FLUID => {
                if idx >= world.inner.fluids.len() {
                    set_error(ERR_NOT_FOUND, "tyndall_collect_particles: unknown fluid id");
                    return 0;
                }
                let fluid = &world.inner.fluids[idx];
                let n = fluid.len();
                if !out.is_null() {
                    let dst = unsafe { std::slice::from_raw_parts_mut(out, cap.min(n)) };
                    for (dst, src) in dst.iter_mut().zip(fluid.particles.iter()) {
                        *dst = vec3_from_rapier(src.pos);
                    }
                }
                clear_error();
                n as u32
            }
            TYNDALL_SOURCE_GRANULAR => {
                if idx >= world.inner.granular_bodies.len() {
                    set_error(
                        ERR_NOT_FOUND,
                        "tyndall_collect_particles: unknown granular id",
                    );
                    return 0;
                }
                let g = &world.inner.granular_bodies[idx];
                let n = g.len();
                if !out.is_null() {
                    let dst = unsafe { std::slice::from_raw_parts_mut(out, cap.min(n)) };
                    for (dst, src) in dst.iter_mut().zip(g.particles.iter()) {
                        *dst = vec3_from_rapier(src.pos);
                    }
                }
                clear_error();
                n as u32
            }
            _ => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "tyndall_collect_particles: unknown source (0=fluid, 1=granular)",
                );
                0
            }
        }
    })
}

/// Accumulated single-shot in-scattered radiance along a line of sight through a particle cloud (reading the world's particles directly).
///
/// Same physical model as [`mps_formula::tyndall_particles::inscatter_through_particles`]; the difference is that the particles are fetched from the world by `(source, id)` instead of being passed in by the caller.
///
/// # Returns
/// `Bool::TRUE` on success, with the radiance written into `out`; on failure `out` is untouched.
///
/// # Safety
/// `world` must be valid; `out` must be writable.
#[unsafe(no_mangle)]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn tyndall_inscatter_from_world(
    world: *const WorldHandle,
    source: u32,
    id: u32,
    origin: Vec3,
    direction: Vec3,
    length: f64,
    smoothing_radius: f64,
    sigma_sca: f64,
    sigma_ext: f64,
    phase: f64,
    light_intensity: f64,
    steps: u32,
    out: *mut f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let (_world_guard, world) =
            match unsafe { require_world(world, "tyndall_inscatter_from_world") } {
                Ok(pair) => pair,
                Err(e) => return e,
            };
        if out.is_null() {
            set_error(
                ERR_NULL_POINTER,
                "tyndall_inscatter_from_world: out is null",
            );
            return Bool::FALSE;
        }
        if let Err(e) = require_finite_ray(origin, direction, "tyndall_inscatter_from_world") {
            return e;
        }

        // Get the particle positions into a local buffer. The renderer calls this once per
        // frame with typically 10³..10⁵ particles; the copy is necessary — the formula
        // layer must not depend on rapier types.
        let idx = id as usize;
        let positions: Vec<[f64; 3]> = match source {
            TYNDALL_SOURCE_FLUID => {
                if idx >= world.inner.fluids.len() {
                    set_error(
                        ERR_NOT_FOUND,
                        "tyndall_inscatter_from_world: unknown fluid id",
                    );
                    return Bool::FALSE;
                }
                world.inner.fluids[idx]
                    .particles
                    .iter()
                    .map(|p| [p.pos.x, p.pos.y, p.pos.z])
                    .collect()
            }
            TYNDALL_SOURCE_GRANULAR => {
                if idx >= world.inner.granular_bodies.len() {
                    set_error(
                        ERR_NOT_FOUND,
                        "tyndall_inscatter_from_world: unknown granular id",
                    );
                    return Bool::FALSE;
                }
                world.inner.granular_bodies[idx]
                    .particles
                    .iter()
                    .map(|p| [p.pos.x, p.pos.y, p.pos.z])
                    .collect()
            }
            _ => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "tyndall_inscatter_from_world: unknown source (0=fluid, 1=granular)",
                );
                return Bool::FALSE;
            }
        };

        // Per-particle mass: for a fluid, the first particle's mass (in SPH they are
        // usually all equal); for a granular body, likewise the first particle. If the
        // masses are not uniform, the channel's semantics are "use the representative
        // value of the first particle" — a common premise inside solvers, noted here so
        // it is not misread.
        let particle_mass = match source {
            TYNDALL_SOURCE_FLUID => world.inner.fluids[idx]
                .particles
                .first()
                .map(|p| p.mass)
                .unwrap_or(1.0),
            _ => world.inner.granular_bodies[idx]
                .particles
                .first()
                .map(|p| p.mass)
                .unwrap_or(1.0),
        };

        let optics = mps_formula::tyndall_particles::ParticleOptics {
            sigma_sca,
            sigma_ext,
            mass: particle_mass,
        };
        let value = mps_formula::tyndall_particles::inscatter_through_particles(
            &positions,
            optics,
            [origin.x, origin.y, origin.z],
            [direction.x, direction.y, direction.z],
            length,
            smoothing_radius,
            phase,
            light_intensity,
            steps,
        );
        match value {
            Some(v) => {
                unsafe {
                    *out = v;
                }
                clear_error();
                Bool::TRUE
            }
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "tyndall_inscatter_from_world: invalid arguments (check direction is \
                     normalised, sigma_ext >= sigma_sca, steps >= 1)",
                );
                Bool::FALSE
            }
        }
    })
}

/// Estimate the **number density** of a particle cloud (per m³) at the query point, reading the world directly.
///
/// The render layer can use it for adaptive sample density: take more samples where the number density is high.
///
/// # Safety
/// `world` must be valid; `out` must be writable.
#[unsafe(no_mangle)]
pub extern "C" fn tyndall_density_from_world(
    world: *const WorldHandle,
    source: u32,
    id: u32,
    query: Vec3,
    smoothing_radius: f64,
    out: *mut f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let (_world_guard, world) =
            match unsafe { require_world(world, "tyndall_density_from_world") } {
                Ok(pair) => pair,
                Err(e) => return e,
            };
        if out.is_null() {
            set_error(ERR_NULL_POINTER, "tyndall_density_from_world: out is null");
            return Bool::FALSE;
        }
        if !vec3_finite(query) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "tyndall_density_from_world: non-finite query",
            );
            return Bool::FALSE;
        }

        let idx = id as usize;
        let positions: Vec<[f64; 3]> = match source {
            TYNDALL_SOURCE_FLUID => {
                if idx >= world.inner.fluids.len() {
                    set_error(
                        ERR_NOT_FOUND,
                        "tyndall_density_from_world: unknown fluid id",
                    );
                    return Bool::FALSE;
                }
                world.inner.fluids[idx]
                    .particles
                    .iter()
                    .map(|p| [p.pos.x, p.pos.y, p.pos.z])
                    .collect()
            }
            TYNDALL_SOURCE_GRANULAR => {
                if idx >= world.inner.granular_bodies.len() {
                    set_error(
                        ERR_NOT_FOUND,
                        "tyndall_density_from_world: unknown granular id",
                    );
                    return Bool::FALSE;
                }
                world.inner.granular_bodies[idx]
                    .particles
                    .iter()
                    .map(|p| [p.pos.x, p.pos.y, p.pos.z])
                    .collect()
            }
            _ => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "tyndall_density_from_world: unknown source (0=fluid, 1=granular)",
                );
                return Bool::FALSE;
            }
        };

        match mps_formula::tyndall_particles::sample_number_density(
            &positions,
            [query.x, query.y, query.z],
            smoothing_radius,
        ) {
            Some(v) => {
                unsafe {
                    *out = v;
                }
                clear_error();
                Bool::TRUE
            }
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "tyndall_density_from_world: smoothing radius must be > 0",
                );
                Bool::FALSE
            }
        }
    })
}

/// Bounding box of a particle cloud (for render-layer frustum culling).
///
/// # Safety
/// `world` must be valid; `out_min` / `out_max` must be writable.
#[unsafe(no_mangle)]
pub extern "C" fn tyndall_bounds_from_world(
    world: *const WorldHandle,
    source: u32,
    id: u32,
    out_min: *mut Vec3,
    out_max: *mut Vec3,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "tyndall_bounds_from_world: world is null");
            return Bool::FALSE;
        };
        if out_min.is_null() || out_max.is_null() {
            set_error(ERR_NULL_POINTER, "tyndall_bounds_from_world: out is null");
            return Bool::FALSE;
        }
        let idx = id as usize;
        let positions: Vec<[f64; 3]> = match source {
            TYNDALL_SOURCE_FLUID => {
                if idx >= world.inner.fluids.len() {
                    set_error(ERR_NOT_FOUND, "tyndall_bounds_from_world: unknown fluid id");
                    return Bool::FALSE;
                }
                world.inner.fluids[idx]
                    .particles
                    .iter()
                    .map(|p| [p.pos.x, p.pos.y, p.pos.z])
                    .collect()
            }
            TYNDALL_SOURCE_GRANULAR => {
                if idx >= world.inner.granular_bodies.len() {
                    set_error(
                        ERR_NOT_FOUND,
                        "tyndall_bounds_from_world: unknown granular id",
                    );
                    return Bool::FALSE;
                }
                world.inner.granular_bodies[idx]
                    .particles
                    .iter()
                    .map(|p| [p.pos.x, p.pos.y, p.pos.z])
                    .collect()
            }
            _ => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "tyndall_bounds_from_world: unknown source (0=fluid, 1=granular)",
                );
                return Bool::FALSE;
            }
        };

        match mps_formula::tyndall_particles::particle_cloud_bounds(&positions) {
            Some((min, max)) => {
                unsafe {
                    *out_min = Vec3 {
                        x: min[0],
                        y: min[1],
                        z: min[2],
                    };
                    *out_max = Vec3 {
                        x: max[0],
                        y: max[1],
                        z: max[2],
                    };
                }
                clear_error();
                Bool::TRUE
            }
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "tyndall_bounds_from_world: particle cloud is empty",
                );
                Bool::FALSE
            }
        }
    })
}

/// Per-channel scattered radiance of a particle cloud: reads the world's particles directly and outputs RGB.
///
/// This is the complete entry point for "coloured light shafts in drifting smoke" — particle-driven + per-channel.
///
/// The six cross-section parameters are always ordered `sca_r/g/b` then `ext_r/g/b`, matching `tyndall_inscatter_spectral`, so hosts can reuse one parameter table.
///
/// # Safety
/// `world` must be valid; `out_r` / `out_g` / `out_b` must be writable.
#[unsafe(no_mangle)]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn tyndall_spectral_from_world(
    world: *const WorldHandle,
    source: u32,
    id: u32,
    origin: Vec3,
    direction: Vec3,
    length: f64,
    smoothing_radius: f64,
    sigma_sca_r: f64,
    sigma_sca_g: f64,
    sigma_sca_b: f64,
    sigma_ext_r: f64,
    sigma_ext_g: f64,
    sigma_ext_b: f64,
    phase: f64,
    light_r: f64,
    light_g: f64,
    light_b: f64,
    steps: u32,
    out_r: *mut f64,
    out_g: *mut f64,
    out_b: *mut f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if out_r.is_null() || out_g.is_null() || out_b.is_null() {
            set_error(ERR_NULL_POINTER, "tyndall_spectral_from_world: out is null");
            return Bool::FALSE;
        }
        let (_world_guard, world) =
            match unsafe { require_world(world, "tyndall_spectral_from_world") } {
                Ok(pair) => pair,
                Err(e) => return e,
            };
        if !vec3_finite(origin) || !vec3_finite(direction) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "tyndall_spectral_from_world: non-finite origin/direction",
            );
            return Bool::FALSE;
        }

        let positions = match collect_positions(world, source, id) {
            Ok(p) => p,
            Err(e) => return e,
        };
        let mass = particle_mass(world, source, id);

        let optics = mps_formula::tyndall_spectral::SpectralOptics {
            sigma_sca_r,
            sigma_sca_g,
            sigma_sca_b,
            sigma_ext_r,
            sigma_ext_g,
            sigma_ext_b,
            mass,
        };
        let light = mps_formula::tyndall_spectral::SpectralLuminance {
            r: light_r,
            g: light_g,
            b: light_b,
        };
        match mps_formula::tyndall_spectral::inscatter_spectral_through_particles(
            &positions,
            optics,
            [origin.x, origin.y, origin.z],
            [direction.x, direction.y, direction.z],
            length,
            smoothing_radius,
            phase,
            light,
            steps,
        ) {
            Some(v) => {
                unsafe {
                    *out_r = v.r;
                    *out_g = v.g;
                    *out_b = v.b;
                }
                clear_error();
                Bool::TRUE
            }
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "tyndall_spectral_from_world: invalid arguments (check direction is \
                     normalised, per-channel sigma_ext >= sigma_sca, steps >= 1)",
                );
                Bool::FALSE
            }
        }
    })
}

/// Validate that `world` is non-null and return a reference, or an already-set error code.
///
/// The five scene entry points each used to repeat this snippet. Extracting it changes one place only and also keeps the error-message format uniform.
///
/// # Safety
/// `world` must be a caller-supplied raw pointer that stays valid until this function returns.
unsafe fn require_world<'a>(
    world: *const WorldHandle,
    who: &str,
) -> Result<(crate::rapier::ffi::types::WorldRef<'a>, &'a WorldHandle), Bool> {
    // Validates null, alignment and the handle magic, then holds the shared
    // world lock for as long as the returned guard lives: a read-only entry
    // can no longer race `world_step`. The entry name goes into the message so
    // a host can locate the call that failed.
    match unsafe { world_ref(world) } {
        Some(pair) => Ok(pair),
        None => {
            set_error(ERR_NULL_POINTER, &format!("{who}: world is null or stale"));
            Err(Bool::FALSE)
        }
    }
}

/// Validate that every component of `origin` / `direction` is finite.
fn require_finite_ray(origin: Vec3, direction: Vec3, who: &str) -> Result<(), Bool> {
    if !vec3_finite(origin) || !vec3_finite(direction) {
        set_error(
            ERR_INVALID_ARGUMENT,
            &format!("{who}: non-finite origin/direction"),
        );
        return Err(Bool::FALSE);
    }
    Ok(())
}
/// Collect the particle positions of the given source from the world.
///
/// Extracted to avoid repeating that match in three entry points — and, apart from `verify_module_mirror`, the only way to make this logic exist only once.
fn collect_positions(world: &WorldHandle, source: u32, id: u32) -> Result<Vec<[f64; 3]>, Bool> {
    let idx = id as usize;
    match source {
        TYNDALL_SOURCE_FLUID => {
            if idx >= world.inner.fluids.len() {
                set_error(ERR_NOT_FOUND, "tyndall: unknown fluid id");
                return Err(Bool::FALSE);
            }
            Ok(world.inner.fluids[idx]
                .particles
                .iter()
                .map(|p| [p.pos.x, p.pos.y, p.pos.z])
                .collect())
        }
        TYNDALL_SOURCE_GRANULAR => {
            if idx >= world.inner.granular_bodies.len() {
                set_error(ERR_NOT_FOUND, "tyndall: unknown granular id");
                return Err(Bool::FALSE);
            }
            Ok(world.inner.granular_bodies[idx]
                .particles
                .iter()
                .map(|p| [p.pos.x, p.pos.y, p.pos.z])
                .collect())
        }
        _ => {
            set_error(
                ERR_INVALID_ARGUMENT,
                "tyndall: unknown source (0=fluid, 1=granular)",
            );
            Err(Bool::FALSE)
        }
    }
}

/// Representative particle mass (usually identical for all particles in SPH).
fn particle_mass(world: &WorldHandle, source: u32, id: u32) -> f64 {
    let idx = id as usize;
    let m = match source {
        TYNDALL_SOURCE_FLUID => world.inner.fluids[idx].particles.first().map(|p| p.mass),
        _ => world.inner.granular_bodies[idx]
            .particles
            .first()
            .map(|p| p.mass),
    };
    m.unwrap_or(1.0)
}
/// Accelerated scalar scattering: a uniform grid brings the density query from `O(N)` down to `O(k)`.
///
/// With fewer particles than the threshold it degrades automatically to the naive path, and the result is **bit-identical**.
///
/// # Safety
/// `world` must be valid; `out` must be writable.
#[unsafe(no_mangle)]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn tyndall_inscatter_from_world_accelerated(
    world: *const WorldHandle,
    source: u32,
    id: u32,
    origin: Vec3,
    direction: Vec3,
    length: f64,
    smoothing_radius: f64,
    sigma_sca: f64,
    sigma_ext: f64,
    phase: f64,
    light_intensity: f64,
    steps: u32,
    out: *mut f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if out.is_null() {
            set_error(
                ERR_NULL_POINTER,
                "tyndall_inscatter_from_world_accelerated: out is null",
            );
            return Bool::FALSE;
        }
        let (_world_guard, world) =
            match unsafe { require_world(world, "tyndall_inscatter_from_world_accelerated") } {
                Ok(pair) => pair,
                Err(e) => return e,
            };
        if !vec3_finite(origin) || !vec3_finite(direction) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "tyndall_inscatter_from_world_accelerated: non-finite origin/direction",
            );
            return Bool::FALSE;
        }
        let positions = match collect_positions(world, source, id) {
            Ok(p) => p,
            Err(e) => return e,
        };
        let optics = mps_formula::tyndall_particles::ParticleOptics {
            sigma_sca,
            sigma_ext,
            mass: particle_mass(world, source, id),
        };
        match mps_formula::tyndall_particles::inscatter_through_particles_accelerated(
            &positions,
            optics,
            [origin.x, origin.y, origin.z],
            [direction.x, direction.y, direction.z],
            length,
            smoothing_radius,
            phase,
            light_intensity,
            steps,
        ) {
            Some(v) => {
                unsafe {
                    *out = v;
                }
                clear_error();
                Bool::TRUE
            }
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "tyndall_inscatter_from_world_accelerated: invalid arguments",
                );
                Bool::FALSE
            }
        }
    })
}
/// **Complete version**: particle-driven + per-channel + multiple scattering + spatial acceleration.
///
/// Combines four previously decided capabilities into one entry point. With `orders = 1` it is equivalent to `tyndall_spectral_from_world` (only one short-circuit in the series sum more).
///
/// # Safety
/// `world` must be valid; all three `out_*` must be writable.
#[unsafe(no_mangle)]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn tyndall_spectral_full_from_world(
    world: *const WorldHandle,
    source: u32,
    id: u32,
    origin: Vec3,
    direction: Vec3,
    length: f64,
    smoothing_radius: f64,
    sigma_sca_r: f64,
    sigma_sca_g: f64,
    sigma_sca_b: f64,
    sigma_ext_r: f64,
    sigma_ext_g: f64,
    sigma_ext_b: f64,
    phase: f64,
    light_r: f64,
    light_g: f64,
    light_b: f64,
    steps: u32,
    orders: u32,
    geometric_factor: f64,
    out_r: *mut f64,
    out_g: *mut f64,
    out_b: *mut f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if out_r.is_null() || out_g.is_null() || out_b.is_null() {
            set_error(
                ERR_NULL_POINTER,
                "tyndall_spectral_full_from_world: out is null",
            );
            return Bool::FALSE;
        }
        let (_world_guard, world) =
            match unsafe { require_world(world, "tyndall_spectral_full_from_world") } {
                Ok(pair) => pair,
                Err(e) => return e,
            };
        if !vec3_finite(origin) || !vec3_finite(direction) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "tyndall_spectral_full_from_world: non-finite origin/direction",
            );
            return Bool::FALSE;
        }
        let positions = match collect_positions(world, source, id) {
            Ok(p) => p,
            Err(e) => return e,
        };
        let optics = mps_formula::tyndall_spectral::SpectralOptics {
            sigma_sca_r,
            sigma_sca_g,
            sigma_sca_b,
            sigma_ext_r,
            sigma_ext_g,
            sigma_ext_b,
            mass: particle_mass(world, source, id),
        };
        let light = mps_formula::tyndall_spectral::SpectralLuminance {
            r: light_r,
            g: light_g,
            b: light_b,
        };
        match mps_formula::tyndall_spectral::inscatter_spectral_full(
            &positions,
            optics,
            [origin.x, origin.y, origin.z],
            [direction.x, direction.y, direction.z],
            length,
            smoothing_radius,
            phase,
            light,
            steps,
            orders,
            geometric_factor,
        ) {
            Some(v) => {
                unsafe {
                    *out_r = v.r;
                    *out_g = v.g;
                    *out_b = v.b;
                }
                clear_error();
                Bool::TRUE
            }
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "tyndall_spectral_full_from_world: invalid arguments",
                );
                Bool::FALSE
            }
        }
    })
}
/// **Particle cloud + continuous spectrum + CIE integration → linear sRGB**.
///
/// This is the last composite entry point in the Tyndall chain. Before it, a host had to choose:
///
/// * `tyndall_spectral_full_from_world` —— particle-driven, but only three discrete wavelengths
/// * `tyndall_inscatter_rgb_uniform` —— CIE integration, but only a uniform medium
///
/// This function has both. The particle mass is read from the world instead of being supplied by the host.
///
/// The output is **linear** sRGB; the display side still has to apply gamma encoding.
///
/// # Safety
/// `world` must be valid; all three `out_*` must be writable.
#[unsafe(no_mangle)]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn tyndall_rgb_from_world(
    world: *const WorldHandle,
    source: u32,
    id: u32,
    diameter: f64,
    refractive_index_real: f64,
    refractive_index_imag: f64,
    origin: Vec3,
    direction: Vec3,
    length: f64,
    smoothing_radius: f64,
    phase: f64,
    light_intensity: f64,
    steps: u32,
    samples: u32,
    out_r: *mut f64,
    out_g: *mut f64,
    out_b: *mut f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if out_r.is_null() || out_g.is_null() || out_b.is_null() {
            set_error(ERR_NULL_POINTER, "tyndall_rgb_from_world: out is null");
            return Bool::FALSE;
        }
        let (_world_guard, world) = match unsafe { require_world(world, "tyndall_rgb_from_world") }
        {
            Ok(pair) => pair,
            Err(e) => return e,
        };
        if let Err(e) = require_finite_ray(origin, direction, "tyndall_rgb_from_world") {
            return e;
        }
        let positions = match collect_positions(world, source, id) {
            Ok(p) => p,
            Err(e) => return e,
        };
        let mass = particle_mass(world, source, id);

        match mps_formula::tyndall_spectral::inscatter_rgb_from_particles(
            &positions,
            diameter,
            refractive_index_real,
            refractive_index_imag,
            mass,
            [origin.x, origin.y, origin.z],
            [direction.x, direction.y, direction.z],
            length,
            smoothing_radius,
            phase,
            light_intensity,
            steps,
            samples,
        ) {
            Some(v) => {
                unsafe {
                    *out_r = v.r;
                    *out_g = v.g;
                    *out_b = v.b;
                }
                clear_error();
                Bool::TRUE
            }
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "tyndall_rgb_from_world: invalid arguments",
                );
                Bool::FALSE
            }
        }
    })
}
