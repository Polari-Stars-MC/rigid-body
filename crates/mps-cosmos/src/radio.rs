//! Interstellar radio propagation (Kelvin space coordinate system, f64).
//!
//! Loosely coupled to `CosmosWorld`: the "reflecting bodies" propagation needs come straight from the cosmos world's
//! rigid-body set (positions are native f64, with no copying from Java); the transceiver (antenna) state is submitted by Java
//! in batches through shared buffers, and the propagation results are read back in batches the same way.
//!
//! The model (equivalent to the old Java-side implementation, all double):
//! - what is emitted is a **spherical wavefront** expanding outwards at [`WAVE_SPEED`]; whichever antenna the wavefront sweeps over
//!   receives one delivery (one wave can reach a near and a far end one after the other and does not vanish just because "someone received it");
//! - the wavefront strength decays as 1/d² and it is only destroyed once it drops below [`NOISE_FLOOR`] (the background noise);
//! - each antenna is evaluated along the direct path plus specular reflection off celestial spheres, at most [`MAX_BOUNCES`] times;
//! - the body hosting the source antenna and the body hosting the target antenna are skipped;
//! - the delivered energy decays as 1/d² over the path length, and each reflection multiplies by [`REFLECT_ATTENUATION`];
//! - the Doppler shift is projected from the relative transmit/receive velocity;
//! - directional antennas are filtered by their beam cone angle; the receiver applies a direction-dependent gain (full coefficient when aimed, lower as it deviates, 0 outside the cone).

use rapier3d::prelude::{RigidBodyHandle, Vector};

/// Maximum number of reflections
pub const MAX_BOUNCES: u32 = 3;
/// Fraction of the energy kept per reflection
pub const REFLECT_ATTENUATION: f64 = 0.8;
/// Minimum distance for a hit test (m)
pub const HIT_EPS: f64 = 1.0e-6;
/// The astronomical unit (m). Kept so callers that sized ranges in AU still compile;
/// the default wave speed no longer uses it.
pub const AU: f64 = 1.495_978_707e11;
/// Default wave speed (m/s): the vacuum speed of light, the same value the Doppler shift divides by.
/// Written as a literal rather than `mps_formula::constants::C` so cbindgen can emit the numeric
/// macro into `cosmos.h`; the two are the same number (see that constant).
///
/// The previous default was `100 * AU` m/s (100 AU/s, about 5.0e13 m/s, far faster than light, so a
/// wavefront crossed interstellar distances in milliseconds). That disagreed with the Doppler formula,
/// which hard-codes vacuum `c`. Worlds that never call [`RadioWorld::set_wave_speed`] now propagate at
/// `c`; Java may still override the speed after the world is built. An invalid override falls back here.
/// Changing this constant changes the propagation delay of every world that never set a wave speed.
pub const WAVE_SPEED: f64 = 299_792_458.0;
/// Background noise floor (W): the wavefront is destroyed once its strength drops below it.
/// Range = [`max_range`] = sqrt(energy / noise floor): 100 W omnidirectional is about 3.16e11 m (≈2.11 AU).
/// At [`WAVE_SPEED`] that flight takes about 1054 s; the old 100 AU/s default crossed it in about 21 ms.
pub const NOISE_FLOOR: f64 = 1.0e-21;
/// Lower bound of the sensitivity floor (W)
pub const MIN_SENSITIVITY: f64 = 1.0e-15;

/// Distance (metres) the wavefront travels before its strength falls below the background noise: `sqrt(energy / noise floor)`.
pub fn max_range(energy: f64) -> f64 {
    (energy.max(0.0) / NOISE_FLOOR).sqrt()
}

/// The beam half-angle read from the Java buffer: any invalid value (not written, NaN, negative) is treated as omnidirectional.
pub fn sanitize_beam_angle(value: f64) -> f64 {
    if value.is_finite() && value > 0.0 {
        value.min(std::f64::consts::PI)
    } else {
        std::f64::consts::PI
    }
}

/// How far the wavefront has expanded (metres): wave speed × age.
fn wave_front(signal: &ActiveSignal, now_ms: u64, wave_speed: f64) -> f64 {
    (now_ms.saturating_sub(signal.birth_ms) as f64 / 1000.0) * wave_speed
}

/// How long the wavefront takes to catch the receiver (seconds): solve `|d0 + v·t| = c·t`.
///
/// Expanded to `(v²−c²)t² + 2(v·d0)t + d0² = 0`, taking the smallest positive root;
/// the wave speed is always greater than the receiver's speed, so a positive root always exists (unless the wave speed was set to ≤ |v|).
/// At rest (v=0) it is simply `|d0| / c`.
fn catch_up_time(origin: Vector, rx_pos: Vector, rx_vel: Vector, speed: f64) -> Option<f64> {
    let d0 = rx_pos - origin;
    let a = rx_vel.length_squared() - speed * speed;
    let b = 2.0 * rx_vel.dot(d0);
    let c0 = d0.length_squared();

    let roots = if a.abs() <= 1.0e-12 {
        // Degenerate case: the receiver's speed exactly equals the wave speed, so it reduces to a linear equation
        if b.abs() <= 1.0e-12 {
            None
        } else {
            Some(-c0 / b)
        }
    } else {
        let disc = (b * b - 4.0 * a * c0).max(0.0);
        let root = disc.sqrt();
        let t1 = (-b - root) / (2.0 * a);
        let t2 = (-b + root) / (2.0 * a);
        match (t1 > 0.0, t2 > 0.0) {
            (true, true) => Some(t1.min(t2)),
            (true, false) => Some(t1),
            (false, true) => Some(t2),
            (false, false) => None,
        }
    };
    roots.filter(|t| t.is_finite() && *t > 0.0)
}

/// An antenna (transceiver) slot - the complete state submitted by Java.
#[derive(Clone, Debug)]
pub struct RadioNode {
    pub id: u64,
    pub pos: Vector,
    pub vel: Vector,
    pub dir: Vector,
    pub frequency: f64,
    pub power: f64,
    pub sensitivity: f64,
    pub rx_gain: f64,
    pub tx_gain: f64,
    /// Transmit beam half-angle (radians, π = omnidirectional)
    pub beam_angle: f64,
    /// Receive beam half-angle (radians, π = omnidirectional): a signal arriving from outside this cone is not received
    pub rx_beam_angle: f64,
    /// Whether the antenna belongs to a rigid body (ship), used to skip interference reflected off the ship itself
    pub owner_body: Option<u64>,
}

impl RadioNode {
    pub fn directional(&self) -> bool {
        self.tx_gain > 1.0 && self.beam_angle < std::f64::consts::PI
    }

    /// Receive direction gain: `coefficient × cos(angle / half_angle × π/2)`.
    ///
    /// - the `coefficient` is `rx_gain` (given by Java per antenna type: 1 for an omnidirectional antenna, larger for a directional antenna / dish);
    /// - the further the incoming direction deviates from the antenna's aiming direction (`dir`), the larger the angle and the lower the gain; aimed straight at it gives full gain;
    /// - an angle beyond `rx_beam_angle` returns 0 outright: outside the receive cone nothing is received.
    pub fn rx_gain_factor(&self, from: Vector) -> f64 {
        NodeView::of(self).gain_from(from)
    }
}

/// Per-node quantities that do not change within a step: the direction is normalised and "the cos of the receive cone" precomputed,
/// so every pairwise test avoids re-normalising and avoids another acos just to answer "is it inside the cone".
#[derive(Clone, Copy)]
struct NodeView {
    id: u64,
    pos: Vector,
    vel: Vector,
    /// The normalised antenna aiming direction; the zero vector means no direction was given (treated as omnidirectional).
    axis: Vector,
    /// Peak coefficient (the rx_gain given by Java).
    coeff: f64,
    /// Receive half-angle (π = omnidirectional).
    beam: f64,
    /// cos(beam); the inside-the-cone test compares against this directly.
    cos_beam: f64,
    omni: bool,
    sensitivity: f64,
    owner_body: Option<u64>,
}

impl NodeView {
    fn of(node: &RadioNode) -> Self {
        let omni = node.rx_beam_angle >= std::f64::consts::PI;
        Self {
            id: node.id,
            pos: node.pos,
            vel: node.vel,
            axis: node.dir.try_normalize().unwrap_or(Vector::ZERO),
            coeff: node.rx_gain.max(0.0),
            beam: if omni {
                std::f64::consts::PI
            } else {
                node.rx_beam_angle
            },
            cos_beam: if omni { -1.0 } else { node.rx_beam_angle.cos() },
            omni,
            sensitivity: node.sensitivity,
            owner_body: node.owner_body,
        }
    }

    /// Receive direction gain of this station for a signal arriving from `from`; 0 = outside the receive cone, not received.
    fn gain_from(&self, from: Vector) -> f64 {
        if self.omni || self.axis == Vector::ZERO {
            return self.coeff;
        }
        let Some(incoming) = (from - self.pos).try_normalize() else {
            return self.coeff;
        };
        let dot = incoming.dot(self.axis).clamp(-1.0, 1.0);
        if dot < self.cos_beam {
            return 0.0; // outside the angle, not accepted (comparing cos saves one acos)
        }
        let t = (dot.acos() / self.beam).clamp(0.0, 1.0);
        self.coeff * (t * std::f64::consts::FRAC_PI_2).cos()
    }
}

/// An active signal (the transmitter's state is snapshotted here and does not change during propagation).
///
/// Propagation does not "scan every receiver every step": at emission time the **earliest arrival instants** are computed analytically
/// (straight-line distance / wave speed) and sorted into a schedule, and as the physical clock advances only the due entries are evaluated.
#[derive(Clone, Debug)]
pub struct ActiveSignal {
    pub id: u64,
    pub birth_ms: u64,
    pub origin: Vector,
    pub origin_vel: Vector,
    pub origin_dir: Vector,
    pub frequency: f64,
    pub energy: f64,
    pub tx_gain: f64,
    pub beam_angle: f64,
    pub owner_body: Option<u64>,
    /// The arrival schedule, sorted by ascending `at_ms` (built at emission time, see [`RadioWorld::build_schedule`]).
    pub schedule: Vec<Arrival>,
    /// How far the schedule has been processed.
    pub cursor: usize,
}

/// One entry of the arrival schedule: the earliest instant this wave can reach a given receiver.
#[derive(Clone, Copy, Debug)]
pub struct Arrival {
    /// Earliest possible wall-clock arrival (ms) = birth instant + straight-line distance / wave speed.
    pub at_ms: u64,
    pub node_id: u64,
    /// The node's index in `nodes` when the schedule was built (used first when due; if the id does not match, fall back to a linear search).
    pub index: usize,
}

/// A reflecting body - taken from the CosmosWorld rigid bodies (positions are read live on every step).
#[derive(Clone, Copy, Debug)]
pub struct Reflector {
    pub handle: RigidBodyHandle,
    pub radius: f64,
}

/// A reflector used by propagation (handle + latest position + radius).
#[derive(Clone, Copy, Debug)]
pub struct ReflectorState {
    pub handle_raw: u64,
    pub pos: Vector,
    pub radius: f64,
}

/// A propagation result (written into the Java read-back buffer).
#[derive(Clone, Copy, Debug)]
pub struct RadioResult {
    pub signal_id: u64,
    pub rx_node_id: u64,
    pub received_power: f64,
    pub received_frequency: f64,
}

/// The radio propagation world. Attached to `CosmosWorld` (one per SpaceWorld in Java).
pub struct RadioWorld {
    nodes: Vec<RadioNode>,
    signals: Vec<ActiveSignal>,
    pub(crate) reflectors: Vec<Reflector>,
    results: Vec<RadioResult>,
    /// The previous step's timestamp (used to purge expired signals)
    last_step_ms: u64,
    /// Wave speed (m/s). Java overrides it through the FFI after building the world; if never set, [`WAVE_SPEED`] is used.
    wave_speed: f64,
}

impl RadioWorld {
    pub fn new() -> Self {
        Self {
            nodes: Vec::new(),
            signals: Vec::new(),
            reflectors: Vec::new(),
            results: Vec::new(),
            last_step_ms: 0,
            wave_speed: WAVE_SPEED,
        }
    }

    /// Set the wave speed (m/s). An invalid value (NaN / ≤0) falls back to the default [`WAVE_SPEED`].
    /// Waves already in flight whose schedule has not started being processed are rescheduled at the new speed; those already processed stay as they are.
    pub fn set_wave_speed(&mut self, speed: f64) {
        self.wave_speed = if speed.is_finite() && speed > 0.0 {
            speed
        } else {
            WAVE_SPEED
        };
        for i in 0..self.signals.len() {
            if self.signals[i].cursor != 0 {
                continue; // some entries were already processed; changing the wave speed midway does not reschedule, to avoid duplicate deliveries
            }
            let schedule = self.build_schedule(&self.signals[i]);
            self.signals[i].schedule = schedule;
        }
    }

    pub fn wave_speed(&self) -> f64 {
        self.wave_speed
    }

    /// Work out analytically "when can this wave reach each receiver at the earliest".
    ///
    /// This is not the straight-line distance at emission divided by the wave speed - the receiver is moving, so the wavefront **catches up** with it:
    /// solve `|d0 + v·t| = c·t` (d0 = the relative position at emission, v = the receiver's snapshotted velocity, c = the wave speed),
    /// take the smallest positive root, and that is the instant the wavefront catches up. At rest it reduces to `|d0| / c`.
    /// By that instant the wavefront has travelled `c·t` in total; if that exceeds the noise-floor range, the wave burns out before catching up and is not scheduled.
    fn build_schedule(&self, signal: &ActiveSignal) -> Vec<Arrival> {
        let speed = self.wave_speed.max(1.0);
        let reach = max_range(signal.energy);
        let mut schedule: Vec<Arrival> = Vec::with_capacity(self.nodes.len());
        for (index, node) in self.nodes.iter().enumerate() {
            let Some(catch_time) = catch_up_time(signal.origin, node.pos, node.vel, speed) else {
                continue;
            };
            if speed * catch_time > reach {
                continue; // the wave burns out before it catches up
            }
            let at_ms = signal.birth_ms + (catch_time * 1000.0).ceil() as u64;
            schedule.push(Arrival {
                at_ms,
                node_id: node.id,
                index,
            });
        }
        schedule.sort_unstable_by_key(|a| a.at_ms);
        schedule
    }

    // ==================== register / unregister ====================

    pub fn register_node(&mut self, node: RadioNode) {
        if let Some(slot) = self.nodes.iter_mut().find(|n| n.id == node.id) {
            *slot = node;
        } else {
            self.nodes.push(node);
        }
    }

    /// Overwrite the whole table with this submission (Java submits every online transceiver each tick).
    pub fn set_nodes(&mut self, nodes: Vec<RadioNode>) {
        self.nodes = nodes;
    }

    pub fn unregister_node(&mut self, id: u64) {
        self.nodes.retain(|n| n.id != id);
    }

    pub fn set_reflectors(&mut self, reflectors: Vec<Reflector>) {
        self.reflectors = reflectors;
    }

    pub fn add_reflector(&mut self, handle: RigidBodyHandle, radius: f64) {
        if !self.reflectors.iter().any(|r| r.handle == handle) {
            self.reflectors.push(Reflector { handle, radius });
        }
    }

    pub fn remove_reflector(&mut self, handle: RigidBodyHandle) {
        self.reflectors.retain(|r| r.handle != handle);
    }

    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    pub fn signal_count(&self) -> usize {
        self.signals.len()
    }

    pub fn reflector_count(&self) -> usize {
        self.reflectors.len()
    }

    pub fn reflectors(&self) -> &[Reflector] {
        &self.reflectors
    }

    // ==================== signals ====================

    pub fn submit_signal(&mut self, signal: ActiveSignal) {
        let mut signal = signal;
        // The arrival schedule is built at emission time: afterwards each step only handles the entries that are "due"
        signal.schedule = self.build_schedule(&signal);
        signal.cursor = 0;
        // For the same id (the same emission event) only the latest entry is kept
        if let Some(existing) = self.signals.iter_mut().find(|s| s.id == signal.id) {
            *existing = signal;
        } else {
            self.signals.push(signal);
        }
    }

    // ==================== propagation ====================

    /// Run one round of wavefront advancement (called after the celestial step, so reflector positions are current).
    /// `now_ms` is supplied by the caller (the world step) and is used to work out how far the wavefront has expanded.
    pub fn step(&mut self, bodies: &[ReflectorState], now_ms: u64) {
        self.results.clear();

        // 1. A wavefront is destroyed once its strength drops below the background noise (range = sqrt(energy / noise floor)).
        //    This step has to run even when nobody is listening, otherwise the wave would stay in the table forever.
        //    But if the schedule still has receivers left to evaluate, keep it: an in-range arrival is always earlier than the burnout instant,
        //    it is only that integer-millisecond quantisation can put both in the same step, and burning out first would swallow deliveries that were due.
        let wave_speed = self.wave_speed;
        self.signals.retain(|s| {
            s.cursor < s.schedule.len()
                || s.energy * dist_att(wave_front(s, now_ms, wave_speed)) >= NOISE_FLOOR
        });

        if self.signals.is_empty() || self.nodes.is_empty() {
            self.last_step_ms = now_ms;
            return;
        }

        // 2. Evaluate only when the schedule is due: for each wave, only the entries with `at_ms <= now` are processed.
        //    One wave reaches the near end before the far end, which is the natural order; each step no longer scans every receiver.
        for i in 0..self.signals.len() {
            // The transmit beam is also precomputed: only a directional antenna needs the test, and the cone's cos is computed once
            let tx_directive =
                self.signals[i].tx_gain > 1.0 && self.signals[i].beam_angle < std::f64::consts::PI;
            let tx_cos_beam = self.signals[i]
                .beam_angle
                .clamp(0.0, std::f64::consts::PI)
                .cos();
            let mut arrived: Vec<RadioResult> = Vec::new();
            let mut cursor = self.signals[i].cursor;
            while cursor < self.signals[i].schedule.len()
                && self.signals[i].schedule[cursor].at_ms <= now_ms
            {
                let arrival = self.signals[i].schedule[cursor];
                cursor += 1;
                // Try the index from schedule-building time first (fast path); if the node table moved, look up by id
                let node = match self.nodes.get(arrival.index) {
                    Some(node) if node.id == arrival.node_id => node,
                    _ => match self.nodes.iter().find(|n| n.id == arrival.node_id) {
                        Some(node) => node,
                        None => continue, // this receiver is gone
                    },
                };
                let rx = NodeView::of(node);
                if let Some(p) =
                    self.trace_path(&self.signals[i], &rx, bodies, tx_directive, tx_cos_beam)
                {
                    arrived.push(p);
                }
            }
            self.signals[i].cursor = cursor;
            self.results.append(&mut arrived);
        }

        self.last_step_ms = now_ms;
    }

    pub fn node_ids(&self) -> impl Iterator<Item = u64> + '_ {
        self.nodes.iter().map(|n| n.id)
    }

    pub fn signal_ids(&self) -> impl Iterator<Item = u64> + '_ {
        self.signals.iter().map(|s| s.id)
    }

    pub fn take_results(&mut self) -> Vec<RadioResult> {
        std::mem::take(&mut self.results)
    }

    pub fn take_results_limited(&mut self, capacity: usize) -> Vec<RadioResult> {
        let count = capacity.min(self.results.len());
        self.results.drain(..count).collect()
    }

    // ==================== path tracing ====================

    fn trace_path(
        &self,
        signal: &ActiveSignal,
        rx: &NodeView,
        bodies: &[ReflectorState],
        tx_directive: bool,
        tx_cos_beam: f64,
    ) -> Option<RadioResult> {
        let floor = rx.sensitivity.max(MIN_SENSITIVITY);

        // Receive direction gain: full when facing the incoming wave, falling as the deviation grows, 0 outside the receive cone (not received)
        let direct_gain = rx.gain_from(signal.origin);
        if direct_gain <= 0.0 {
            return None;
        }

        let to_rx = rx.pos - signal.origin;
        let distance = to_rx.length();
        if distance <= HIT_EPS {
            return None;
        }

        // Transmit beam test: is the transmitter -> receiver direction inside the beam (comparing cos saves one acos)
        if tx_directive {
            let cos_axis = (to_rx.dot(signal.origin_dir) / distance).clamp(-1.0, 1.0);
            if cos_axis < tx_cos_beam {
                return None;
            }
        }

        // Even the strongest possible direct power would not be received -> no need to compute occluders at all
        if signal.energy * dist_att(distance) * direct_gain <= floor {
            return None;
        }

        // The bodies the source and target sit on (an antenna on a planet's surface is not occluded by that planet itself).
        // The owner_body (rigid-body handle) takes precedence; as a fallback, "the position is inside the sphere" is used.
        let source_body = signal
            .owner_body
            .and_then(|h| bodies.iter().position(|r| r.handle_raw == h))
            .or_else(|| {
                bodies
                    .iter()
                    .position(|r| signal.origin.distance(r.pos) <= r.radius * 1.02)
            });
        let target_body = rx
            .owner_body
            .and_then(|h| bodies.iter().position(|r| r.handle_raw == h))
            .or_else(|| {
                bodies
                    .iter()
                    .position(|r| rx.pos.distance(r.pos) <= r.radius * 1.02)
            });

        // 1) Try the direct path (skipping the source's and target's bodies); record the first blocking body
        let direct_blocker =
            first_blocker_idx(signal.origin, rx.pos, bodies, source_body, target_body);
        if direct_blocker.is_none() {
            return self.finish(signal, rx, distance, 1.0, direct_gain);
        }

        // 2) Direct path blocked -> one specular reflection off the sphere of a third body M (not the blocker itself)
        //    the reflection point P on the sphere satisfies angle(origin->P, P->M) == angle(P->M, P->rx)
        //    solved as a reflection on the circle inside the plane through A, B and M (a 2D problem).
        let mut best: Option<(f64, f64, f64)> = None; // (path_len, att, receive gain)
        for (i, r) in bodies.iter().enumerate() {
            if source_body == Some(i) || target_body == Some(i) || direct_blocker == Some(i) {
                continue; // the source's and target's bodies plus the blocking body are not used as reflectors
            }
            // Pre-filter: a body that is out of reach by direction or strength is skipped, without that 360-point coarse sweep
            if !planet_may_reflect(signal, tx_directive, rx, r, floor) {
                continue;
            }
            if let Some((p_len, att, point)) =
                sphere_reflect_path(signal.origin, rx.pos, r.pos, r.radius, bodies, i)
            {
                // The incoming direction is taken at the reflection point and likewise goes through the receive direction gain
                let gain = rx.gain_from(point);
                if gain <= 0.0 {
                    continue;
                }
                if best.is_none_or(|(bl, _, _)| p_len < bl) {
                    best = Some((p_len, att, gain));
                }
            }
        }

        let (path_len, reflect_att, rx_gain) = best?;
        self.finish(signal, rx, path_len, reflect_att, rx_gain)
    }

    fn finish(
        &self,
        signal: &ActiveSignal,
        rx: &NodeView,
        path_len: f64,
        reflect_att: f64,
        rx_gain: f64,
    ) -> Option<RadioResult> {
        let received = signal.energy * dist_att(path_len) * reflect_att * rx_gain;
        if received <= rx.sensitivity.max(MIN_SENSITIVITY) {
            return None;
        }
        let los = (rx.pos - signal.origin).try_normalize()?;
        let v_rel = rx.vel.dot(los) - signal.origin_vel.dot(los);
        let freq = signal.frequency * (1.0 + v_rel / 299_792_458.0);
        Some(RadioResult {
            signal_id: signal.id,
            rx_node_id: rx.id,
            received_power: received,
            received_frequency: freq.max(0.01),
        })
    }
}

impl Default for RadioWorld {
    fn default() -> Self {
        Self::new()
    }
}

/// Whether the ray A->B is truncated by some body (skipping the `skip` set); returns the nearest hit distance.
fn first_blocker(
    a: Vector,
    b: Vector,
    bodies: &[ReflectorState],
    skip_source: Option<usize>,
    skip_target: Option<usize>,
) -> Option<f64> {
    let dir = (b - a).try_normalize()?;
    let max_dist = a.distance(b);
    bodies
        .iter()
        .enumerate()
        .filter(|(i, _)| Some(*i) != skip_source && Some(*i) != skip_target)
        .filter_map(|(_, r)| ray_sphere_hit(a, dir, max_dist, r.pos, r.radius))
        // `total_cmp` gives NaN a total order too, so malicious or bad input cannot panic at the FFI boundary.
        .min_by(|x, y| x.total_cmp(y))
}

/// Returns the index of the first body that truncates A->B (None when nothing truncates).
fn first_blocker_idx(
    a: Vector,
    b: Vector,
    bodies: &[ReflectorState],
    skip_source: Option<usize>,
    skip_target: Option<usize>,
) -> Option<usize> {
    let dir = (b - a).try_normalize()?;
    let max_dist = a.distance(b);
    bodies
        .iter()
        .enumerate()
        .filter(|(i, _)| Some(*i) != skip_source && Some(*i) != skip_target)
        .filter_map(|(i, r)| ray_sphere_hit(a, dir, max_dist, r.pos, r.radius).map(|t| (i, t)))
        .min_by(|(_, x), (_, y)| x.total_cmp(y))
        .map(|(i, _)| i)
}

/// Ray-sphere intersection: returns t (> HIT_EPS and < max_dist).
fn ray_sphere_hit(
    a: Vector,
    dir: Vector,
    max_dist: f64,
    center: Vector,
    radius: f64,
) -> Option<f64> {
    let oc = a - center;
    let b = oc.dot(dir);
    let c = oc.length_squared() - radius * radius;
    let disc = b * b - c;
    if disc < 0.0 {
        return None;
    }
    let sqrt = disc.sqrt();
    let mut t = -b - sqrt;
    if t <= HIT_EPS {
        t = -b + sqrt;
    }
    if t > HIT_EPS && t < max_dist {
        Some(t)
    } else {
        None
    }
}

/// The (cos, sin) sample table for the coarse spherical-reflection sweep: uniformly sampled, computed once globally and shared by all callers.
/// Previously every sample point computed sin/cos on the fly, so one reflection search cost hundreds of trigonometric calls.
const SCAN_SAMPLES: usize = 128;
static SCAN_TRIG: std::sync::OnceLock<[(f64, f64); SCAN_SAMPLES]> = std::sync::OnceLock::new();

fn scan_trig() -> &'static [(f64, f64); SCAN_SAMPLES] {
    SCAN_TRIG.get_or_init(|| {
        let mut table = [(0.0f64, 0.0f64); SCAN_SAMPLES];
        for (i, slot) in table.iter_mut().enumerate() {
            let theta = -std::f64::consts::PI
                + 2.0 * std::f64::consts::PI * (i as f64) / (SCAN_SAMPLES as f64);
            *slot = (theta.cos(), theta.sin());
        }
        table
    })
}

/// Pre-filter: could this body possibly reflect this wave onto this receiver?
/// All three criteria are cheap (direction angle / strength / whether the wave can reach at all); failing one skips the entire reflection search
/// (a 360-point coarse sweep plus a bisection per segment, a few microseconds each time).
fn planet_may_reflect(
    signal: &ActiveSignal,
    tx_directive: bool,
    rx: &NodeView,
    planet: &ReflectorState,
    floor: f64,
) -> bool {
    let to_planet = planet.pos - signal.origin;
    let d1 = to_planet.length();
    if d1 <= planet.radius {
        return false; // the wave source is inside the sphere, so there is no reflection to speak of
    }
    // 1) strength: by the time the wave reaches this body it is already below the background noise -> it cannot get there
    if signal.energy * dist_att(d1) < NOISE_FLOOR {
        return false;
    }
    // 2) strength: even the shortest reflected path (the triangle inequality d1+d2 is a lower bound) misses the receive threshold -> no chance
    let d2 = (rx.pos - planet.pos).length();
    if signal.energy * dist_att(d1 + d2) * REFLECT_ATTENUATION * rx.coeff <= floor {
        return false;
    }
    // 3) direction angle: with a directional transmitter the whole body lies outside the beam -> the wavefront never sweeps it
    if tx_directive {
        let cos_axis = (to_planet.dot(signal.origin_dir) / d1).clamp(-1.0, 1.0);
        let half = (planet.radius / d1).clamp(0.0, 1.0).asin();
        let limit = (signal.beam_angle + half)
            .clamp(0.0, std::f64::consts::PI)
            .cos();
        if cos_axis < limit {
            return false;
        }
    }
    true
}

/// One specular reflection path off sphere M (a 3D spherical mirror-image approximation):
/// the reflection point P lies on the sphere inside the plane through A, B and M and makes the angles of incidence and reflection equal.
/// The point is approached by an angular bisection inside the plane, then both A->P and P->B are checked for truncation by other bodies.
fn sphere_reflect_path(
    a: Vector,
    b: Vector,
    center: Vector,
    radius: f64,
    bodies: &[ReflectorState],
    mirror_idx: usize,
) -> Option<(f64, f64, Vector)> {
    let va = a - center;
    let vb = b - center;
    let da = va.length();
    let db = vb.length();
    if da <= radius || db <= radius {
        return None;
    }

    // Solve for the spherical reflection point P inside the plane through A, B and M.
    // The law of reflection (angle of incidence = angle of reflection) is equivalent to: P is on the sphere and
    //   the positions of (A−P)·(B−P) and P satisfy the tangent symmetry condition.
    // Angular bisection inside the plane: take the reference direction e1 = the direction of A, the normal e3 = e1 × the direction of B,
    // and e2 = e3×e1. Let P(θ) = center + (e1·cosθ + e2·sinθ)·radius.
    // The reflection-angle difference f(θ) = angle(in, normal) − angle(out, normal) crosses zero monotonically.
    // Uses a sweep plus a per-segment bisection (numerically robust, the cost is negligible: reflectors are few).

    let e1 = va / da;
    let e3 = va.cross(vb).try_normalize()?;
    let e2 = e3.cross(e1).try_normalize()?;

    // Reflection-point facing constraint: P must lie on the front hemisphere visible to both A and B
    // Front hemisphere (for A): with the dot product of (P−A) and (P−M) along the A·P direction below 0 it is meaningless, so compute it directly.
    // The reflection-angle difference function g(θ): find the θ where angle of incidence == angle of reflection
    let g_at = |c: f64, s: f64| -> f64 {
        let p = center + (e1 * c + e2 * s) * radius;
        let normal = (p - center).try_normalize();
        let Some(normal) = normal else {
            return f64::MAX;
        };
        let in_dir = (a - p).try_normalize();
        let out_dir = (b - p).try_normalize();
        let (Some(in_dir), Some(out_dir)) = (in_dir, out_dir) else {
            return f64::MAX;
        };
        // Incidence and exit must come from outside the reflecting surface (inside the visible hemisphere)
        if in_dir.dot(normal) <= 1e-9 || out_dir.dot(normal) <= 1e-9 {
            return f64::MAX;
        }
        // Equal reflection angles <=> equal cosines of the two angles (cos is monotone on [0,π]); compare the dots directly, saving two acos calls
        in_dir.dot(normal) - out_dir.dot(normal)
    };
    let g = |theta: f64| -> f64 { g_at(theta.cos(), theta.sin()) };

    // Locate the sign-change interval with a coarse sweep, then refine by bisection.
    // 128 points (2.8°) is enough to bracket the root interval, and 30 bisections already squeeze it below 1e-9 rad,
    // so a denser coarse sweep would only compute g() for nothing (each call also does two normalisations).
    let table = scan_trig();
    let mut best_theta: Option<f64> = None;
    let mut prev_theta = -std::f64::consts::PI;
    let mut prev_g = g(prev_theta);
    for i in 1..=SCAN_SAMPLES {
        let (c, s) = table[i % SCAN_SAMPLES];
        let theta =
            -std::f64::consts::PI + 2.0 * std::f64::consts::PI * (i as f64) / (SCAN_SAMPLES as f64);
        let cur_g = g_at(c, s);
        if prev_g.is_finite() && cur_g.is_finite() && prev_g * cur_g <= 0.0 {
            // Bisect inside [prev_theta, theta]
            let mut lo = prev_theta;
            let mut hi = theta;
            let mut glo = prev_g;
            for _ in 0..30 {
                let mid = 0.5 * (lo + hi);
                let gmid = g(mid);
                if !gmid.is_finite() {
                    break;
                }
                if glo * gmid <= 0.0 {
                    hi = mid;
                } else {
                    lo = mid;
                    glo = gmid;
                }
            }
            let theta_opt = 0.5 * (lo + hi);
            if best_theta.is_none_or(|bt| g(theta_opt).abs() < g(bt).abs()) {
                best_theta = Some(theta_opt);
            }
        }
        prev_theta = theta;
        prev_g = cur_g;
    }

    let theta = best_theta?;
    let p = center + (e1 * theta.cos() + e2 * theta.sin()) * radius;
    let normal = (p - center).try_normalize()?;
    let in_dir = (a - p).try_normalize()?;
    let out_dir = (b - p).try_normalize()?;
    let err = (in_dir.dot(normal) - out_dir.dot(normal)).abs();
    if err > 1e-5 {
        return None;
    }
    let path_len = a.distance(p) + p.distance(b);

    // Verify that neither segment is truncated by other bodies
    let skip_mirror = Some(mirror_idx);
    let src_block = first_blocker(a, p, bodies, None, skip_mirror);
    if src_block.is_some() {
        return None;
    }
    let dst_block = first_blocker(p, b, bodies, skip_mirror, None);
    if dst_block.is_some() {
        return None;
    }

    Some((path_len, REFLECT_ATTENUATION, p))
}

/// Distance attenuation: 1/d² (a game link-budget model; no frequency-dependent Friis loss)
fn dist_att(distance: f64) -> f64 {
    if distance <= 1.0 {
        1.0
    } else {
        1.0 / (distance * distance)
    }
}

// The unit tests have moved to the mps-test mirror file crates/mps-test/src/cosmos/radio.rs.
// (Repository convention: source crates carry no #[cfg(test)] modules, see AGENTS.md.)
