// ── Particle → volumetric-scattering coupling ───────────────────────
//
// Turns the **particle distribution** of an SPH fluid / granular medium into optical quantities,
// so a light shaft changes as the smoke/dust flows instead of being a static texture.
//
// ## Data flow
//
// ```text
// rapier FluidWorld.particles   (pos, mass, density)     ← produced by the SPH solve
// rapier GranularWorld.particles(pos, mass, radius)      ← produced by the DEM solve
//          ↓ this module
// local number density sampled along the ray n(s)
//          ↓ tyndall::inscatter_along_ray
// accumulated scattered radiance L
// ```
//
// ## Why the number density is recomputed from the particle distribution
//
// `FluidParticle.density` is the SPH **mass density** (kg/m³, a Poly6 kernel sum), whereas
// scattering needs a **number density** (particles/m³). The two differ by the single-particle mass:
//
// ```text
// n = ρ / m_particle
// ```
//
// But the SPH `density` is a kernel-weighted density **at the particle positions**, so sampling it
// directly at an arbitrary point is biased (the space between particles is empty). So a
// **position-queryable kernel-weighted number density** is provided here: a distance-weighted sum
// over the particles near the query point, using the Poly6 kernel.
//
// ## One trade-off that must be stated
//
// Real SPH particles are **discrete points** and the space between them is empty. Computed
// strictly from the particles, a light shaft would show "grainy speckle" instead of a continuous
// beam.
//
// Real smoke looks like a continuous medium because the particle count is enormous (above 10⁶).
// Rendering usually applies **kernel smoothing** to smear discrete particles into a continuous
// density field — that is exactly what `sample_number_density` is for here.

/// The optical contribution parameters of a single particle.
///
/// Keeps "how big a particle is and how strongly it scatters" in one place, for
/// [`sample_number_density`] and [`inscatter_through_particles`] to use.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ParticleOptics {
    /// Single-particle scattering cross-section `σ_sca` (m²).
    pub sigma_sca: f64,
    /// Single-particle extinction cross-section `σ_ext` (m²), must be `>= sigma_sca`.
    pub sigma_ext: f64,
    /// Single-particle mass (kg), used to convert the SPH mass density into a number density.
    pub mass: f64,
}

impl ParticleOptics {
    /// Validation: `sigma_ext >= sigma_sca >= 0`, `mass > 0`, everything finite.
    pub fn is_valid(&self) -> bool {
        self.sigma_sca.is_finite()
            && self.sigma_ext.is_finite()
            && self.mass.is_finite()
            && self.sigma_sca >= 0.0
            && self.sigma_ext >= self.sigma_sca
            && self.mass > 0.0
    }
}

/// Poly6 kernel (the standard SPH kernel, used to smear discrete particles into a continuous density).
///
/// `W(r, h) = (315 / (64π h⁹)) · (h² - r²)³` for `r < h`; otherwise `0`.
///
/// Poly6 is chosen because **the project already has an implementation of it**
/// (`fluid_sph_poly6_kernel`); keeping the physical convention identical matters more than
/// switching to a kernel that is "nicer for rendering" — otherwise the same smoke would have
/// mismatched density distributions in the solver and in the renderer.
pub fn poly6_kernel(distance: f64, smoothing_radius: f64) -> Option<f64> {
    if !distance.is_finite() || !smoothing_radius.is_finite() {
        return None;
    }
    if distance < 0.0 || smoothing_radius <= 0.0 {
        return None;
    }
    let h = smoothing_radius;
    if distance >= h {
        return Some(0.0);
    }
    let h2 = h * h;
    let r2 = distance * distance;
    let diff = h2 - r2;
    Some(315.0 / (64.0 * std::f64::consts::PI * h.powi(9)) * diff.powi(3))
}

/// Kernel-weighted estimate of the **number density** (particles/m³) at the query point.
///
/// For every particle in `positions` it evaluates `W(|p - query|, h)` and sums:
///
/// ```text
/// n(query) = Σ_i W(|p_i - query|, h)
/// ```
///
/// Note that **no division by mass is needed** — the Poly6 kernel is already normalised, so `Σ W`
/// directly estimates "how many particles are in a unit volume". When starting from the SPH mass
/// density `ρ`, use `n = ρ / m_particle`.
///
/// # Parameters
/// * `positions` particle positions, as `[(x, y, z); N]`
/// * `query` query point
/// * `smoothing_radius` kernel radius `h`
///
/// # Returns
/// `Some(n)`; `None` when `h <= 0` or a value is non-finite.
pub fn sample_number_density(
    positions: &[[f64; 3]],
    query: [f64; 3],
    smoothing_radius: f64,
) -> Option<f64> {
    if !smoothing_radius.is_finite() || smoothing_radius <= 0.0 {
        return None;
    }
    if !query.iter().all(|v| v.is_finite()) {
        return None;
    }
    let mut sum = 0.0;
    for p in positions {
        if !p.iter().all(|v| v.is_finite()) {
            continue;
        }
        let dx = p[0] - query[0];
        let dy = p[1] - query[1];
        let dz = p[2] - query[2];
        let r = (dx * dx + dy * dy + dz * dz).sqrt();
        sum += poly6_kernel(r, smoothing_radius)?;
    }
    Some(sum)
}

/// Convert the SPH **mass density** into a **number density**.
///
/// ```text
/// n = ρ / m_particle
/// ```
///
/// `FluidParticle.density` is `ρ` (the Poly6 kernel-weighted mass density). This conversion is an
/// alternative route to [`sample_number_density`]: when the host already has the solver's `density`
/// it is far cheaper than rescanning the particles (O(1) vs O(N)).
///
/// # Returns
/// `Some(n)`; `None` when `mass <= 0` or non-finite.
pub fn number_density_from_mass_density(mass_density: f64, particle_mass: f64) -> Option<f64> {
    if !mass_density.is_finite() || !particle_mass.is_finite() {
        return None;
    }
    if mass_density < 0.0 || particle_mass <= 0.0 {
        return None;
    }
    Some(mass_density / particle_mass)
}

/// Accumulated single-scattering radiance along a line of sight through a particle cloud.
///
/// `steps` sample points are taken uniformly over `[origin, origin + direction·length]`; each point
/// gets its local number density from [`sample_number_density`] and Beer–Lambert accumulation is
/// applied:
///
/// ```text
/// L = Σ_k  T(s_k) · σ_sca · n(s_k) · p(θ) · I_light · Δs
/// T(s_k) = exp(-σ_ext · Σ_{j<k} n(s_j) · Δs)
/// ```
///
/// The difference from [`crate::tyndall::inscatter_along_ray`]: there the number density is
/// **constant**, whereas here it is **resampled** from the particle distribution at every step, so
/// the varying thickness of the smoke is reproduced.
///
/// # Parameters
/// * `positions` / `optics` the particle cloud
/// * `origin` ray origin
/// * `direction` ray direction (**must already be normalised**)
/// * `length` ray length
/// * `smoothing_radius` kernel radius `h`
/// * `phase` the phase function at that scattering angle
/// * `light_intensity` incident light intensity
/// * `steps` number of sample segments, `>= 1`
///
/// # Returns
/// `Some(radiance)`; `None` when the parameters are invalid.
#[allow(clippy::too_many_arguments)]
pub fn inscatter_through_particles(
    positions: &[[f64; 3]],
    optics: ParticleOptics,
    origin: [f64; 3],
    direction: [f64; 3],
    length: f64,
    smoothing_radius: f64,
    phase: f64,
    light_intensity: f64,
    steps: u32,
) -> Option<f64> {
    if !optics.is_valid() {
        return None;
    }
    if !origin.iter().all(|v| v.is_finite())
        || !direction.iter().all(|v| v.is_finite())
        || !length.is_finite()
        || !phase.is_finite()
        || !light_intensity.is_finite()
    {
        return None;
    }
    if length < 0.0 || phase < 0.0 || light_intensity < 0.0 || steps == 0 {
        return None;
    }
    // The direction must be normalised: otherwise the physical length of Δs is wrong and the whole integral is distorted.
    let norm =
        (direction[0] * direction[0] + direction[1] * direction[1] + direction[2] * direction[2])
            .sqrt();
    if (norm - 1.0).abs() > 1e-6 {
        return None;
    }
    if length == 0.0 || positions.is_empty() {
        return Some(0.0);
    }

    let n_steps = steps as f64;
    let ds = length / n_steps;
    let scattered = optics.sigma_sca * phase * light_intensity;
    let mut trans = 1.0;
    let mut sum = 0.0;

    for k in 0..steps {
        // Sample at the segment midpoint, consistent with the midpoint method in `inscatter_along_ray`.
        let t = (k as f64 + 0.5) * ds;
        let q = [
            origin[0] + direction[0] * t,
            origin[1] + direction[1] * t,
            origin[2] + direction[2] * t,
        ];
        let n = sample_number_density(positions, q, smoothing_radius)?;

        // Beer–Lambert: multiply by the transmittance first, then accumulate this segment's contribution.
        sum += trans * n * scattered * ds;
        // The attenuation caused by this segment.
        trans *= (-optics.sigma_ext * n * ds).exp();
        // Once everything is attenuated, later segments cannot contribute, so exit early (saving the O(N·steps) sampling).
        if trans < 1e-12 {
            break;
        }
    }
    Some(sum)
}

/// Estimate the **bounding box** of a particle cloud (for render-layer frustum culling).
///
/// # Returns
/// `Some((min, max))`; `None` when there are no particles or non-finite values make the box meaningless.
pub fn particle_cloud_bounds(positions: &[[f64; 3]]) -> Option<([f64; 3], [f64; 3])> {
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    let mut any = false;
    for p in positions {
        if !p.iter().all(|v| v.is_finite()) {
            continue;
        }
        any = true;
        for i in 0..3 {
            if p[i] < min[i] {
                min[i] = p[i];
            }
            if p[i] > max[i] {
                max[i] = p[i];
            }
        }
    }
    if any { Some((min, max)) } else { None }
}
// ── Spatial acceleration: uniform grid ──────────────────────────────
//
// `sample_number_density` is O(N): every query scans all particles. Inside
// `inscatter_through_particles` it is called `steps` times, for a total cost of `O(steps·N)`.
//
// For `steps = 128` and `N = 10⁶` that is 128 million kernel evaluations per frame, which is
// unacceptable.
//
// ## Why a uniform grid rather than a k-d tree / BVH
//
// The SPH kernel radius `h` is a **constant**, so every query is a "fixed-radius neighbourhood".
// Under that premise the uniform grid is the optimal structure:
//
// * building the grid is `O(N)`
// * a query scans only its own cell + the 26 neighbours
// * a k-d tree needs `O(N log N)` to build and is rebuilt every frame, so it is actually slower for a fixed radius
//
// ## Choosing the cell size
//
// `cell_size = h`: a query point spans at most 2 cells, so only 3×3×3 = 27 neighbours are scanned.
// With `cell_size < h` the neighbour count grows; with `> h` the particle count per cell grows.
// `= h` is the balance point.

/// Uniform-grid index.
///
/// Built from the particle positions by [`UniformGrid::build`], after which
/// [`UniformGrid::number_density`] gives `O(k)` queries.
pub struct UniformGrid {
    /// Cell edge length (the kernel radius `h`).
    cell_size: f64,
    /// The particle indices of each cell.
    cells: std::collections::HashMap<(i64, i64, i64), Vec<u32>>,
    /// Particle positions (aligned with the indices).
    positions: Vec<[f64; 3]>,
    /// Number of valid particles that went into the grid.
    count: usize,
}

impl UniformGrid {
    /// Build the grid from the particle positions.
    ///
    /// `smoothing_radius` is used as the cell edge length. Particles with non-finite positions are
    /// **skipped** (same tolerance as `sample_number_density`) but are kept in `positions` so the
    /// indices stay aligned — they simply can never be hit by a query.
    ///
    /// # Returns
    /// `Some(grid)`; `None` when `h <= 0` or non-finite.
    pub fn build(positions: &[[f64; 3]], smoothing_radius: f64) -> Option<Self> {
        if !smoothing_radius.is_finite() || smoothing_radius <= 0.0 {
            return None;
        }
        let mut cells: std::collections::HashMap<(i64, i64, i64), Vec<u32>> =
            std::collections::HashMap::new();
        let mut count = 0usize;
        for (i, p) in positions.iter().enumerate() {
            if !p.iter().all(|v| v.is_finite()) {
                continue;
            }
            let key = Self::cell_of(*p, smoothing_radius);
            cells.entry(key).or_default().push(i as u32);
            count += 1;
        }
        Some(Self {
            cell_size: smoothing_radius,
            cells,
            positions: positions.to_vec(),
            count,
        })
    }

    /// Number of valid particles (non-finite ones skipped).
    pub fn len(&self) -> usize {
        self.count
    }

    /// Whether the grid is empty.
    pub fn is_empty(&self) -> bool {
        self.count == 0
    }

    /// Number of cells (useful for observing how clustered the particle distribution is).
    pub fn cell_count(&self) -> usize {
        self.cells.len()
    }

    fn cell_of(p: [f64; 3], h: f64) -> (i64, i64, i64) {
        (
            (p[0] / h).floor() as i64,
            (p[1] / h).floor() as i64,
            (p[2] / h).floor() as i64,
        )
    }

    /// Kernel-weighted number-density estimate at the query point (`O(k)`, where `k` is the number of particles in the neighbourhood).
    ///
    /// **Bit-identical** to [`sample_number_density`] (same Poly6 kernel, same rule for skipping
    /// non-finite particles); only the search range shrinks from all particles to 27 neighbouring
    /// cells.
    pub fn number_density(&self, query: [f64; 3], smoothing_radius: f64) -> Option<f64> {
        if !smoothing_radius.is_finite() || smoothing_radius <= 0.0 {
            return None;
        }
        if !query.iter().all(|v| v.is_finite()) {
            return None;
        }
        // The cell size must match the one used when building the grid, otherwise the neighbour offsets are computed wrongly.
        if (smoothing_radius - self.cell_size).abs() > 1e-12 {
            return None;
        }
        let (cx, cy, cz) = Self::cell_of(query, self.cell_size);
        let mut sum = 0.0;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let key = (cx + dx, cy + dy, cz + dz);
                    let Some(bucket) = self.cells.get(&key) else {
                        continue;
                    };
                    for &idx in bucket {
                        let p = self.positions[idx as usize];
                        let ex = p[0] - query[0];
                        let ey = p[1] - query[1];
                        let ez = p[2] - query[2];
                        let r = (ex * ex + ey * ey + ez * ez).sqrt();
                        sum += poly6_kernel(r, smoothing_radius)?;
                    }
                }
            }
        }
        Some(sum)
    }
}

/// Accelerated single-scattering integral along a line of sight through a particle cloud (channel-agnostic / scalar).
///
/// The same physical model as [`inscatter_through_particles`], but a [`UniformGrid`] brings each
/// step's density query from `O(N)` down to `O(k)`.
///
/// Total cost `O(N + steps·k)` instead of `O(steps·N)`.
#[allow(clippy::too_many_arguments)]
pub fn inscatter_through_particles_accelerated(
    positions: &[[f64; 3]],
    optics: ParticleOptics,
    origin: [f64; 3],
    direction: [f64; 3],
    length: f64,
    smoothing_radius: f64,
    phase: f64,
    light_intensity: f64,
    steps: u32,
) -> Option<f64> {
    // With few particles, building the grid is not worth it (HashMap overhead > a direct scan).
    // Rule of thumb: go naive when a single step would scan fewer than 64 particles.
    const GRID_THRESHOLD: usize = 64;
    if positions.len() < GRID_THRESHOLD {
        return inscatter_through_particles(
            positions,
            optics,
            origin,
            direction,
            length,
            smoothing_radius,
            phase,
            light_intensity,
            steps,
        );
    }

    let grid = UniformGrid::build(positions, smoothing_radius)?;
    inscatter_with_sampler(
        &grid,
        optics,
        origin,
        direction,
        length,
        smoothing_radius,
        phase,
        light_intensity,
        steps,
    )
}

/// Integrate using the given grid. Extracted so the accelerated and naive versions share the
/// accumulation logic (the tests also use it to verify the two paths agree).
#[allow(clippy::too_many_arguments)]
fn inscatter_with_sampler(
    grid: &UniformGrid,
    optics: ParticleOptics,
    origin: [f64; 3],
    direction: [f64; 3],
    length: f64,
    smoothing_radius: f64,
    phase: f64,
    light_intensity: f64,
    steps: u32,
) -> Option<f64> {
    if !optics.is_valid() {
        return None;
    }
    if !origin.iter().all(|v| v.is_finite())
        || !direction.iter().all(|v| v.is_finite())
        || !length.is_finite()
        || !phase.is_finite()
        || !light_intensity.is_finite()
    {
        return None;
    }
    if length < 0.0 || phase < 0.0 || light_intensity < 0.0 || steps == 0 {
        return None;
    }
    let norm =
        (direction[0] * direction[0] + direction[1] * direction[1] + direction[2] * direction[2])
            .sqrt();
    if (norm - 1.0).abs() > 1e-6 {
        return None;
    }
    if length == 0.0 || grid.is_empty() {
        return Some(0.0);
    }

    let n_steps = steps as f64;
    let ds = length / n_steps;
    let scattered = optics.sigma_sca * phase * light_intensity;
    let mut trans = 1.0;
    let mut sum = 0.0;
    for k in 0..steps {
        let t = (k as f64 + 0.5) * ds;
        let q = [
            origin[0] + direction[0] * t,
            origin[1] + direction[1] * t,
            origin[2] + direction[2] * t,
        ];
        let n = grid.number_density(q, smoothing_radius)?;
        sum += trans * n * scattered * ds;
        trans *= (-optics.sigma_ext * n * ds).exp();
        if trans < 1e-12 {
            break;
        }
    }
    Some(sum)
}
