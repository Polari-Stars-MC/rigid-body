//! **Whole-world snapshots**: write the entire universe (config + frame graph + all bodies + gravity sources) into one file.
//!
//!  §7's `domain_store` stores **one domain**: it saves the subtree's topology, state and names,
//! but **not the bodies' definitions** (mass, inertia, body type, damping). So that archive can only be read back in the same process:
//! the host has to rebuild the bodies with the same parameters first before the archived state has anywhere to land.
//!
//! This module fills that gap: `WorldArchive` stores the **body definitions** too, so that
//!
//! ```text
//! save -> process exits -> a new process reads it back -> keep stepping
//! ```
//!
//! actually holds (a cold start).
//!
//! # What is stored, and why
//!
//! | content | why it has to be stored |
//! | --- | --- |
//! | world config (`dt` / integrator / softening / gravity anchor / solver iterations / CCD) | without it the defaults are used and the trajectory diverges from the first step |
//! | timestamp (`i64` microseconds) | the continuation has to resume on the same timeline |
//! | frame graph (topology / level / name / origin / orientation / angular velocity / sector / domain) | see  |
//! | **body definitions**: mass, principal inertia, body type, `gravity_scale`, damping | these are **inputs** that coordinates cannot be derived from |
//! | body state: frame, in-frame coordinates, velocity, orientation | authoritative state |
//! | n-body gravity sources (handle + mass) | without them the bodies stop attracting each other - and **no number reports an error** |
//! | celestial sources (the position / frame of a `CelestialSource`) | as above |
//! | **per-body environment configuration** (`PerturbationConfig`: drag, radiation pressure, solar wind, dynamical friction, eclipse, tide; since v8) | they are inputs of the acceleration as well: a body restored without them flies with no drag and no solar pressure, and **no number reports an error** |
//! | **space weather** (`Option<SpaceWeather>`; since v8) | the F10.7 modulation multiplies every atmospheric density, so losing it silently flies the mean profile and the decay rate is wrong |
//! | **atmosphere model** (`Option<AtmosphereModel>`; since v8) | the forced-planet selector decides which density profile the drag path evaluates; dropping it changes the drag force silently |
//! | **flight-controller configuration** (the `FlightConfig` of every attached controller; since v9) | a controller owns its body's translation / velocity / attitude and applies its own gravity; a cold start without it falls back to plain rigid-body integration, so the aircraft stops flying and **no number reports an error** |
//! | **radio sub-world** (enabled flag, wave speed, transceiver table, reflector table; since v9) | a restored world without it has radio disabled and every antenna / reflector gone: propagation silently stops while the host believes it is running |
//!
//! # Deliberately not stored
//!
//! This list is meant to be **complete**: anything missing from it is something a cold start
//! silently loses. Every entry below is reset to the state a freshly created world has - i.e.
//! **off / empty** - by `CosmosWorld::restore_world`, so a restored world can never inherit it
//! from the world it replaced (`restore_world_in_place` is the one place that guarantees it).
//!
//! - **Colliders**: `mps-cosmos` never creates a collider (`satellite_builder` only sets inertia), so there is
//!   no geometry to store. Storing colliders is `mps-core`'s business.
//! - **Radius**: only the derived inertia is kept on a rigid body, and the radius itself cannot be read back. Storing the radius would mean inverting
//!   `I = 2/5 m r²`, which is numerically unstable for small `r`. Storing the **inertia** is exact and is the quantity actually used.
//! - **Flight-controller runtime state**: the pilot controls and the step counter. The **configuration**
//!   of every attached controller is stored and restored (since v9); what is reset is the runtime half.
//!   The controls are a per-tick host input (the host re-sends them after a cold start anyway) and the
//!   counter is a monotonic report, so starting both from zero is exact rather than a loss - and it is
//!   the only thing that can be done: they describe one process's inputs, not the scene.
//! - **Radio runtime state**: the signals in flight (with their precomputed arrival schedules), the
//!   wavefront clock (`last_step_ms`) and the pending result queue. The enabled flag, the wave speed,
//!   the transceiver table and the reflector table **are** stored since v9; what is dropped is "how far
//!   a wave emitted before the save has travelled", which is moment state of one process.
//! - **The Kahan accumulators**: per-body numeric scratch, rebuilt lazily on a body's first appearance.
//!   Starting from zero is exact; carrying them over would start one body's compensated sum for another.
//! - **The shared arena's contents**: only the capacity is stored. The arena is an output channel mapped by
//!   the host, and replaying the previous process's readings into a new one would show stale values.
//!
//! # Format (v1, with the sections appended since)
//!
//! The same primitives as `domain_store` (LEB128 varint, zigzag, FNV-1a checksum, atomic write),
//! so both sides behave identically in terms of robustness.
//!
//! ```text
//! u32 magic "MPSW" | u16 version | u8 reserved | u64 checksum
//! varint timestamp_micros(zigzag)
//! config: varint dt bits / 3×f64 gravity / varint iterations / varint ccd / f64 softening /
//!       u8 integrator / varint verlet substeps
//! varint frame_count | see below per frame
//! varint body_count  | see below per body
//! varint nbody_count | per source { varint idx_delta, varint gen, f64 mass }
//! varint celestial_count | per source { u8 body_id, 3×f64 position, varint frame_plus1, varint max_degree }
//! varint domain_count | per slot { varint index, u32 edge_exp, varint len + payload }
//! physical environment: 3×f64 sun position / u8 central-body form [+ identity] /
//!       bool adaptive / f64 tolerance / u8 relativistic mode                        (v4)
//! u8 arena_section(1 = present, 0 = absent) [varint max_bodies, varint max_commands]   (v2)
//! u8 cls_section(1 = present, 0 = absent)                                             (v7)
//!     varint cls_count | per entry { varint idx_delta, varint generation, u8 class_tag,
//!                                   varint frame_plus1 [, varint star_index] }
//! u8 env_section(1 = present, 0 = absent)                                             (v8)
//!     varint perturbation_count
//!         per entry { varint idx_delta, varint generation, u8 switch_bits, 12×f64 }
//!     u8 space_weather(1 = present, 0 = absent) [3×f64 f107 / f107_ref / alpha]
//!     u8 atmosphere_model(1 = present, 0 = absent) [u8 model_code]
//! u8 flight_section(1 = present, 0 = absent)                                           (v9)
//!     varint flight_count
//!         per entry { varint idx_delta, varint generation, one FlightConfig }
//! u8 radio_section(1 = present, 0 = absent)                                            (v9)
//!     u8 enabled(0 = disabled: no further bytes in this section)
//!     [f64 wave_speed | varint node_count | per node see below |
//!      varint reflector_count | per reflector { varint idx_delta, varint generation, f64 radius }]
//! ```
//!
//! The v9 `FlightConfig` record is written **unconditionally, in declaration order**, and a rotor is
//! `f64 radius, varint n_blades, f64 chord, f64 hinge_offset, f64 lift_slope, f64 zero_lift_alpha,
//! f64 profile_cd0, f64 cd_k` (`FlightConfig` is `rotor`, `tail_rotor`, then
//! `rotor_omega`, `flat_plate_area`, `tail_boom`, `dt`, `stations`, `air_density`, `gravity`).
//! A radio node is `varint id, 3×f64 pos, 3×f64 vel, 3×f64 dir, 7×f64 (frequency, power,
//! sensitivity, rx_gain, tx_gain, beam_angle, rx_beam_angle), u8 owner_present [, varint owner]` -
//! again the declaration order of [`crate::radio::RadioNode`], so a reordered field cannot silently
//! re-label a stored value. No runtime cache is written anywhere (see "Deliberately not stored").
//!
//! The v8 `12×f64` of a perturbation record are written **unconditionally, in
//! `PerturbationConfig`'s declaration order** (`drag_coefficient`, `area`, `reflectivity`,
//! `optical_area`, `solar_wind_proton_density`, `solar_wind_speed`, `solar_wind_area`,
//! `friction_background_density`, `friction_coulomb_log`, `love_number_k2`, `tidal_q`,
//! `tidal_radius`), and the six `bool` switches travel in `switch_bits`
//! (bit 0 drag, 1 solar pressure, 2 solar wind, 3 dynamical friction, 4 eclipse, 5 tide). No
//! field is elided against a default value, so the encoder and the decoder are symmetric line
//! for line and **changing a default never changes what a stored file means**; the cost is
//! paid only by the bodies that actually carry a configuration (an unconfigured world writes
//! `flag + count(0)`).
//!
//! A frame record is `varint idx_delta, varint parent_plus1, varint level_plus1, u8 flags`, then
//! the flag-selected fields in bit order (origin / rotation / omega / name / sector / domain), and,
//! since v7, an optional `varint length + StoredCoord` exact anchor at the very end - so a frame
//! without an anchor keeps exactly its v6 bytes.
//!
//! | version | read | write | what changed |
//! | ------- | ---- | ----- | ------------ |
//! | v1 | read | write | the original format |
//! | v2 | read | write | tail: optional shared arena capacity |
//! | v3 | read | write | body records may carry an orientation quaternion |
//! | v4 | read | write | tail: physical-environment section |
//! | v5 | read | write | non-solar celestial sources carry a category + name |
//! | v6 | read | write | `central_body` became a full [`CelestialIdentity`] |
//! | v7 | read | write | per-frame exact anchor and the declared-body-class tail section |
//! | v8 | read | write | tail: per-body perturbation configuration, space weather, atmosphere model |
//! | v9 | read | write | tail: flight-controller configuration, radio sub-world (nodes / reflectors / wave speed) |

use crate::flight::controller::FlightConfig;
use crate::frames::{FrameId, FrameLevel};
use crate::offset::{Offset, Position};
use crate::perturbation::SpaceWeather;
use crate::radio::RadioNode;
use crate::sector::SectorIndex;
use crate::world::PerturbationConfig;
use mps_formula::rotor::RotorParams;
use mps_formula::spaceflight::AtmosphereModel;
use rapier3d::prelude::{RigidBodyHandle, RigidBodyType, Rotation, Vector};
use std::fs;
use std::io::{Error, ErrorKind, Result};
use std::path::{Path, PathBuf};

use crate::domain_store::{
    body_type_code, body_type_from, fnv1a64, get_f64, get_i128, get_quat, get_str, get_varint,
    put_f64, put_i128, put_quat, put_str, put_varint, put_vec3, unzigzag_i64, write_atomically,
    zigzag_i64,
};

/// World snapshot magic number (written little-endian as `MPSW`).
pub const WORLD_ARCHIVE_MAGIC: u32 = 0x5753_504D;
/// World snapshot format version.
///
/// v6: `central_body` went from a bare solar-system id to a full identity (`CelestialIdentity`: kind + name),
/// symmetric with the celestial-source table encoding - when a host registers a nearby star as the central body, the old encoding could only write
/// `CELESTIAL_ID_UNKNOWN`, which is necessarily incompatible on read-back.
///
/// v7: a frame record may carry an exact anchor ([`ArchivedFrame::anchor`]), and the tail gains an
/// optional declared-body-class section ([`ArchivedBody::class`]). Both are optional, so every v1..v6
/// archive still decodes; the reverse does not hold, because an old program cannot know either field.
///
/// v8: the tail gains one section with the **environment configuration** the force laws consume:
/// the per-body [`PerturbationConfig`](crate::world::PerturbationConfig) of every body that has
/// one, the world's [`crate::perturbation::SpaceWeather`] and its
/// [`AtmosphereModel`](mps_formula::spaceflight::AtmosphereModel) override. All three used to be
/// dropped by a save, so a cold start silently flew a world without drag, radiation pressure,
/// solar wind, friction, eclipse attenuation, tides and the solar-activity density modulation -
/// the trajectory diverged from the first step and no number reported an error. A v1..v7 archive
/// decodes with all three unset and says so through [`WorldArchive::environment_config_lost`].
///
/// v9: the tail gains two further sections with the **configuration** of the two runtime scenes the
/// world can own: the [`FlightConfig`] of every attached flight controller
/// ([`ArchivedFlightController`]), and the radio sub-world's enabled flag / wave speed /
/// transceiver table / reflector table ([`ArchivedRadio`]). Both used to be dropped by a save, so a
/// cold start silently turned a flying aircraft back into a falling rigid body and a radio scene
/// into a dead one - with no number reporting an error. The runtime half (pilot controls, step
/// counter, signals in flight, wavefront clock) is deliberately **not** stored. A v1..v8 archive
/// decodes with no controller and radio disabled, and says so through
/// [`WorldArchive::flight_controllers_lost`] / [`WorldArchive::radio_config_lost`].
pub const WORLD_ARCHIVE_VERSION: u16 = 9;
/// Oldest version that can be read.
///
/// Migration policy: **new fields are always optional**, so an old archive can be read by a new program (`from_v1` only fills in defaults).
/// The reverse does not hold - an old program must reject a new archive, because a missing field cannot be filled in.
pub const WORLD_ARCHIVE_MIN_VERSION: u16 = 1;
/// World snapshot extension.
pub const WORLD_ARCHIVE_EXT: &str = "mpsworld";

/// Field-presence bits in a frame record.
const F_ORIGIN: u8 = 1 << 0;
const F_ROTATION: u8 = 1 << 1;
const F_OMEGA: u8 = 1 << 2;
const F_NAME: u8 = 1 << 3;
const F_SECTOR: u8 = 1 << 4;
const F_DOMAIN: u8 = 1 << 5;

/// The frame carries the exact anchor the host attached (added in v7).
const F_ANCHOR: u8 = 1 << 6;
const F_KNOWN: u8 = F_ORIGIN | F_ROTATION | F_OMEGA | F_NAME | F_SECTOR | F_DOMAIN | F_ANCHOR;

/// Field-presence bits in a body record.
const B_ANGVEL: u8 = 1 << 0;

/// The body carries an orientation quaternion (added in v3).
const B_ROTATION: u8 = 1 << 1;
const B_KNOWN: u8 = B_ANGVEL | B_ROTATION;

/// Presence flag of the v7 body-class tail section (same convention as the angular-velocity one).
const BODY_CLASS_SECTION_PRESENT: u8 = 1;

/// Presence flag of the v8 environment-configuration tail section.
const ENVIRONMENT_SECTION_PRESENT: u8 = 1;

/// Presence flag of the v9 flight-controller tail section.
const FLIGHT_SECTION_PRESENT: u8 = 1;

/// Presence flag of the v9 radio-sub-world tail section.
const RADIO_SECTION_PRESENT: u8 = 1;

/// Bit `true` switches inside a v8 perturbation record (the `bool` fields of
/// [`PerturbationConfig`](crate::world::PerturbationConfig)).
const P_DRAG: u8 = 1 << 0;
const P_SOLAR: u8 = 1 << 1;
const P_SOLAR_WIND: u8 = 1 << 2;
const P_DYNAMICAL_FRICTION: u8 = 1 << 3;
const P_ECLIPSE: u8 = 1 << 4;
const P_TIDAL: u8 = 1 << 5;
const P_SWITCH_KNOWN: u8 =
    P_DRAG | P_SOLAR | P_SOLAR_WIND | P_DYNAMICAL_FRICTION | P_ECLIPSE | P_TIDAL;

/// One frame in the snapshot.
#[derive(Clone, Debug, PartialEq)]
pub struct ArchivedFrame {
    /// Frame id.
    pub id: FrameId,
    /// Parent frame.
    pub parent: Option<FrameId>,
    /// Level.
    pub level: Option<FrameLevel>,
    /// Name.
    pub name: Option<String>,
    /// Origin (parent-frame coordinates).
    pub origin: Offset,
    /// Orientation (relative to the parent).
    pub rotation: Rotation,
    /// Angular velocity.
    pub omega: Vector,
    /// Sector lattice metadata.
    pub sector: Option<(SectorIndex, u32)>,
    /// Domain metadata (96-byte index + edge-length exponent).
    pub domain: Option<([u8; 96], u32)>,
    /// **Exact anchor** the host attached to this frame, if any (since v7).
    ///
    /// Archive-only state: [`Self::origin`] above stays authoritative for physics, and the anchor
    /// exists so a save file can keep a catalogue value f64 cannot hold at 1e21 m, where one f64
    /// step is already 262144 m. A frame without an annotated anchor writes no extra bytes, which is
    /// what every frame did before v7.
    pub anchor: Option<crate::storage::StoredCoord>,
}

/// One body in the snapshot: the **definition** (needed to rebuild) + the **state** (authoritative values).
#[derive(Clone, Debug, PartialEq)]
pub struct ArchivedBody {
    /// Handle.
    pub handle: RigidBodyHandle,
    /// Body type.
    pub body_type: RigidBodyType,
    /// Mass (kg).
    pub mass: f64,
    /// Principal inertia diagonal (kg·m²).
    pub principal_inertia: Vector,
    /// `gravity_scale`.
    pub gravity_scale: f64,
    /// Linear damping.
    pub linear_damping: f64,
    /// Angular damping.
    pub angular_damping: f64,
    /// Centre of mass (local).
    pub local_com: Vector,
    /// The frame it belongs to; `None` = the root frame.
    pub frame: Option<FrameId>,
    /// Authoritative position (in-frame; root-frame coordinates when it has no frame).
    pub position: Position,
    /// Authoritative velocity.
    pub velocity: Vector,
    /// Angular velocity.
    pub angular_velocity: Vector,
    /// Orientation (quaternion). The identity quaternion means "upright" and occupies no file bytes in that case.
    pub rotation: Rotation,
    /// **Declared class** of this body, if the host classified it (since v7).
    ///
    /// `None` = the host never classified it, which is legal and is what every archive before v7
    /// means. A v7 archive that genuinely cannot carry the classification says so through
    /// [`WorldArchive::body_class_lost`], so a caller can tell "the host never classified" from
    /// "this archive could not say"; both lead to different decisions.
    pub class: Option<crate::body_role::BodyClass>,
}

/// One body's **environment configuration** in the snapshot (since v8).
///
/// Only bodies that actually carry a configuration get a record: a body with no
/// [`PerturbationConfig`] costs not one byte, which is what every body did before v8. The
/// configuration itself is an acceleration input (drag, radiation pressure, solar wind,
/// dynamical friction, eclipse attenuation, tide), so a body restored without it accelerates
/// differently and nothing reports an error.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ArchivedPerturbation {
    /// The body the configuration belongs to.
    pub handle: RigidBodyHandle,
    /// The configuration, field for field.
    pub config: PerturbationConfig,
}

/// One attached flight controller in the snapshot (since v9).
///
/// What is stored is the **configuration** [`FlightConfig`] and the body handle it was created
/// for. That is enough to rebuild the controller exactly: `FlightController::new` derives every
/// evaluation from these fields, so a restored controller flies the saved configuration
/// bit-for-bit.
///
/// What is **not** stored is the controller's runtime half: the pilot controls and the step
/// counter. Both are per-process inputs / reports rather than scene configuration, so a restored
/// controller starts at zeroed controls and `steps == 0` - documented behaviour, not a silent loss.
#[derive(Clone, Copy, Debug)]
pub struct ArchivedFlightController {
    /// The flown body (the handle `flight_controller_create` was given).
    pub handle: RigidBodyHandle,
    /// The controller configuration, field for field.
    pub config: FlightConfig,
}

impl PartialEq for ArchivedFlightController {
    /// Compares the handle exactly and every configuration scalar **by bits**.
    ///
    /// [`FlightConfig`] has no `PartialEq` (it mirrors the published C struct and lives in the
    /// flight model, which has no use for one), and `f64 ==` would call `NaN != NaN`: an archive is
    /// a byte stream, so equality has to mean "the same stored bits", which is exactly what a
    /// round trip has to reproduce.
    fn eq(&self, other: &Self) -> bool {
        self.handle == other.handle && same_flight_config(&self.config, &other.config)
    }
}

/// Bit-for-bit comparison of two [`FlightConfig`]s (see [`ArchivedFlightController`]'s `PartialEq`).
fn same_flight_config(a: &FlightConfig, b: &FlightConfig) -> bool {
    fn same_rotor(a: &RotorParams, b: &RotorParams) -> bool {
        a.radius.to_bits() == b.radius.to_bits()
            && a.n_blades == b.n_blades
            && a.chord.to_bits() == b.chord.to_bits()
            && a.hinge_offset.to_bits() == b.hinge_offset.to_bits()
            && a.lift_slope.to_bits() == b.lift_slope.to_bits()
            && a.zero_lift_alpha.to_bits() == b.zero_lift_alpha.to_bits()
            && a.profile_cd0.to_bits() == b.profile_cd0.to_bits()
            && a.cd_k.to_bits() == b.cd_k.to_bits()
    }
    same_rotor(&a.rotor, &b.rotor)
        && same_rotor(&a.tail_rotor, &b.tail_rotor)
        && a.rotor_omega.to_bits() == b.rotor_omega.to_bits()
        && a.flat_plate_area.to_bits() == b.flat_plate_area.to_bits()
        && a.tail_boom.to_bits() == b.tail_boom.to_bits()
        && a.dt.to_bits() == b.dt.to_bits()
        && a.stations == b.stations
        && a.air_density.to_bits() == b.air_density.to_bits()
        && a.gravity.to_bits() == b.gravity.to_bits()
}

/// One radio transceiver as it travels through the archive (since v9).
///
/// A copy of [`RadioNode`] with an equality implementation: [`RadioNode`] is a runtime submission
/// type and has no `PartialEq`, while the archive has to be comparable (tests assert that a
/// save -> load -> save round trip reproduces the same table). `from_node` / `to_node` are the only
/// conversion points, so a new field on `RadioNode` shows up as a compile error here instead of
/// being silently left out of the file.
#[derive(Clone, Debug, PartialEq)]
pub struct ArchivedRadioNode {
    /// The node's stable id (`register_node` replaces by id).
    pub id: u64,
    /// Position (m).
    pub pos: Vector,
    /// Velocity (m/s).
    pub vel: Vector,
    /// Antenna aiming direction (not necessarily normalised).
    pub dir: Vector,
    /// Carrier frequency (Hz).
    pub frequency: f64,
    /// Transmit power (W).
    pub power: f64,
    /// Receiver sensitivity (W).
    pub sensitivity: f64,
    /// Receive gain coefficient.
    pub rx_gain: f64,
    /// Transmit gain coefficient.
    pub tx_gain: f64,
    /// Transmit beam half-angle (radians, π = omnidirectional).
    pub beam_angle: f64,
    /// Receive beam half-angle (radians, π = omnidirectional).
    pub rx_beam_angle: f64,
    /// The rigid body the antenna belongs to, as the raw packed handle the radio layer uses.
    pub owner_body: Option<u64>,
}

impl ArchivedRadioNode {
    /// Copy the fields of a runtime node into the archive form.
    pub fn from_node(node: &RadioNode) -> Self {
        Self {
            id: node.id,
            pos: node.pos,
            vel: node.vel,
            dir: node.dir,
            frequency: node.frequency,
            power: node.power,
            sensitivity: node.sensitivity,
            rx_gain: node.rx_gain,
            tx_gain: node.tx_gain,
            beam_angle: node.beam_angle,
            rx_beam_angle: node.rx_beam_angle,
            owner_body: node.owner_body,
        }
    }

    /// Rebuild the runtime node (the inverse of [`Self::from_node`]).
    pub fn to_node(&self) -> RadioNode {
        RadioNode {
            id: self.id,
            pos: self.pos,
            vel: self.vel,
            dir: self.dir,
            frequency: self.frequency,
            power: self.power,
            sensitivity: self.sensitivity,
            rx_gain: self.rx_gain,
            tx_gain: self.tx_gain,
            beam_angle: self.beam_angle,
            rx_beam_angle: self.rx_beam_angle,
            owner_body: self.owner_body,
        }
    }
}

/// One reflecting body in the snapshot (since v9).
///
/// [`crate::radio::Reflector`] is `Copy` but has no `PartialEq`; the archive keeps the same two
/// fields in a comparable type. The radius is stored as the world holds it (the reflector API does
/// not validate it), so a round trip reproduces the reflector exactly.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ArchivedReflector {
    /// The reflecting rigid body.
    pub handle: RigidBodyHandle,
    /// Reflection radius (m).
    pub radius: f64,
}

/// The radio sub-world in the snapshot (since v9).
///
/// `None` on [`WorldArchive::radio`] means radio was **disabled**; `Some` means it was enabled and
/// the whole configuration is here. Signals in flight, their precomputed arrival schedules, the
/// wavefront clock and the pending result queue are runtime state of one process and are not
/// stored (see the module's "Deliberately not stored" list): a restored world re-enables radio with
/// the same nodes, reflectors and wave speed, and starts with an empty sky.
#[derive(Clone, Debug, PartialEq)]
pub struct ArchivedRadio {
    /// Wave speed (m/s), finite and positive.
    pub wave_speed: f64,
    /// The transceiver table, in registration order.
    pub nodes: Vec<ArchivedRadioNode>,
    /// The reflector table, in registration order.
    pub reflectors: Vec<ArchivedReflector>,
}

/// One n-body gravity source.
///
/// **Storing only the mass is not enough**: `NBodySource` also carries the "discrete point masses of an irregular mass distribution" and near-field parameters.
/// Storing only `gm` would make an irregular source degrade to a single point mass after read-back - the gravity changes and **no number reports an error**
/// (the trajectory just slowly diverges). This kind of silent degradation is exactly what this module has to avoid.
#[derive(Clone, Debug, PartialEq)]
pub struct ArchivedNBody {
    /// The source rigid-body handle.
    pub handle: RigidBodyHandle,
    /// Total gravitational parameter `G·mass`.
    pub gm: f64,
    /// Discrete point masses (local coordinates + their own `gm`).
    pub points: Vec<(Vector, f64)>,
    /// Bounding-sphere radius of the point distribution; `0` = the near-field branch is disabled.
    pub bounding_radius: f64,
    /// Near-field threshold factor; `0` = use the module default.
    pub near_field_factor: f64,
}

/// One celestial source.
///
/// What is stored is **every writable field** of `CelestialSource`, not just the position: `enabled` and the pre-filtered
/// J zonal coefficients both change the force law. Storing only the position would quietly change the replayed world's gravity - the trajectory just slowly
/// diverges, without an error.
#[derive(Clone, Debug, PartialEq)]
pub struct ArchivedCelestial {
    /// Celestial data id (the stable ordinal of `CelestialBodyId`).
    ///
    /// A non-solar-system body (a star / exoplanet) is written as `CELESTIAL_ID_UNKNOWN`; the real identity is in
    /// `body_kind` + `body_name`.
    pub body_id: u8,
    /// Kind of a non-solar-system body; `None` = a solar-system body (use `body_id`).
    ///
    /// When this is `Some`, `body_id` must be `CELESTIAL_ID_UNKNOWN`.
    pub body_kind: Option<CelestialBodyKind>,
    /// **Name** of a non-solar-system body.
    ///
    /// A name rather than a table index: reordering `NEARBY_STARS` / `EXOPLANETS` would make an index silently point at
    /// a different body, while a name would not. The cost is a few dozen extra bytes per source - and there are usually only a handful of them.
    pub body_name: Option<String>,
    /// Position (in the coordinates of its frame).
    pub position: Vector,
    /// The frame it is in; `None` = the root frame.
    pub frame: Option<FrameId>,
    /// Degree of the spherical-harmonic expansion.
    pub max_sh_degree: u32,
    /// Whether it takes part in force evaluation.
    pub enabled: bool,
    /// The pre-filtered J zonal coefficients (effective length in `j_zonal_n`).
    pub j_zonal: [f64; 5],
    /// Effective length of `j_zonal`.
    pub j_zonal_n: u8,
}

/// One **registered domain** in the snapshot.
///
/// The registry state is part of the world state: without it, "unloaded domains" vanish after a cold start - and the bodies in those
/// domains are stored in the snapshot with their **frozen Fixed body type** (`domain_unload` freezes them).
/// The restored world would then leave those bodies permanently at rest, with no error at all.
#[derive(Clone, Debug, PartialEq)]
pub struct ArchivedDomainSlot {
    /// The domain frame.
    pub frame: FrameId,
    /// Whether it is loaded (false = unloaded, and it has to be frozen again after restoring).
    pub loaded: bool,
}

/// The snapshot of a whole world.
#[derive(Clone, Debug, PartialEq)]
pub struct WorldArchive {
    /// Timestamp (`i64` microseconds).
    pub timestamp: i64,
    /// Integration step (seconds).
    pub dt: f64,
    /// Global gravity anchor.
    pub gravity: Vector,
    /// Constraint-solver iterations.
    pub solver_iterations: u32,
    /// CCD substeps.
    pub ccd_substeps: u32,
    /// The n-body softening square term.
    pub n_body_softening_sq: f64,
    /// Integrator number (the stable ordinal of `OrbitIntegration`).
    pub integrator: u8,
    /// Number of Verlet substeps.
    pub verlet_substeps: u32,
    /// The frame table (ascending id).
    pub frames: Vec<ArchivedFrame>,
    /// The body table (ascending handle).
    pub bodies: Vec<ArchivedBody>,
    /// The n-body gravity source table.
    pub n_body: Vec<ArchivedNBody>,
    /// The celestial source table.
    pub celestials: Vec<ArchivedCelestial>,
    /// The domain registry (including each domain's loaded state).
    pub domains: Vec<ArchivedDomainSlot>,
    /// The **capacity** of the shared arena (max_bodies, max_commands); None = no arena.
    ///
    /// Only the capacity is stored, not the contents: the arena is an output channel mapped by the host, not world state.
    pub arena: Option<(u32, u32)>,
    /// The Sun's position (the direction reference for radiation pressure and the solar wind, v4).
    ///
    /// Without it, after a cold start it reverts to the "current world" value - the radiation-pressure direction changes silently, and the trajectory just
    /// slowly drifts without an error.
    pub sun_position: Vector,
    /// Stable id of the central body (the `CelestialBodyId` ordinal; None = none).
    ///
    /// From v6 it is a full identity (a solar-system id, or kind + name): with a nearby star as the central body,
    /// a bare id cannot hold it and only `CELESTIAL_ID_UNKNOWN` could be written - such an archive is necessarily incompatible on read-back.
    pub central_body: Option<CelestialIdentity>,
    /// Adaptive-substep switch (v4).
    pub adaptive_substeps: bool,
    /// Adaptive-substep tolerance.
    pub adaptive_tolerance: f64,
    /// Stable ordinal of the relativistic-correction mode.
    pub relativistic_correction: u8,
    /// **How far the runtime f64 origin of an annotated frame is from the exact anchor**
    /// (metres, maximum over all frames; `0` when no frame carries an anchor), since v7.
    ///
    /// Filled in by [`decode_world`] only: a world being saved ignores it. It is reported instead
    /// of hidden because the whole point of [`ArchivedFrame::anchor`] is precision, and at 1e21 m
    /// one f64 step is 262144 m - a caller has to be able to see how much of the saved position the
    /// physics side (which keeps using `origin`) can actually represent.
    pub anchor_rounding_m: f64,
    /// **Whether this decode lost the declared body classes** (a v6 or older archive has no class
    /// section), since v7.
    ///
    /// `true` means every [`ArchivedBody::class`] is `None` because the archive could not say, not
    /// because the host never classified anything. Same reasoning as the domain archive's
    /// `body_class_lost`: "unclassified" and "unknown" lead to different decisions.
    pub body_class_lost: bool,
    /// **Per-body environment configuration** (drag / radiation pressure / solar wind /
    /// dynamical friction / eclipse / tide), sorted by handle, since v8.
    ///
    /// A body without a record never had a [`PerturbationConfig`]; a v7 or older archive has no
    /// records at all and reports that through [`Self::environment_config_lost`].
    pub perturbations: Vec<ArchivedPerturbation>,
    /// The **solar-activity (F10.7) modulation** of every atmospheric density, since v8.
    ///
    /// `None` = no modulation, which is the default and the pre-v8 behaviour: the drag path then
    /// returns the mean model's density bit for bit. Losing a `Some` silently multiplies nothing
    /// while the host believes the Sun is active, so it is stored rather than re-configured.
    pub space_weather: Option<SpaceWeather>,
    /// The **forced planet** of the drag path (`COSMOS_ATMOSPHERE_*`), since v8.
    ///
    /// `None` = infer the profile from the central body's name (the default and the pre-v8
    /// behaviour). Losing a `Some` flies the wrong density profile, silently.
    pub atmosphere_model: Option<AtmosphereModel>,
    /// **Whether this decode lost the environment configuration** (a v7 or older archive has no
    /// v8 section), since v8.
    ///
    /// `true` means [`Self::perturbations`] / [`Self::space_weather`] /
    /// [`Self::atmosphere_model`] are empty because the file **could not say**, not because the
    /// world never configured anything - the same distinction [`Self::body_class_lost`] draws for
    /// the class section. A caller that flies a satellite is expected to treat `true` as "this
    /// archive cannot be trusted to reproduce the drag / radiation-pressure environment".
    pub environment_config_lost: bool,
    /// **The configuration of every attached flight controller**, sorted by handle, since v9.
    ///
    /// Only the configuration and the body handle travel: the pilot controls and the step counter
    /// are runtime state and are reset on restore (see [`ArchivedFlightController`]). A body
    /// without a record never had a controller; a v8 or older archive has no records at all and
    /// reports that through [`Self::flight_controllers_lost`].
    pub flight_controllers: Vec<ArchivedFlightController>,
    /// **The radio sub-world** (nodes / reflectors / wave speed), since v9.
    ///
    /// `None` = radio disabled, which is the default and the pre-v9 behaviour. Losing an enabled
    /// sub-world silently stops all propagation, so it is stored rather than re-configured by the
    /// host.
    pub radio: Option<ArchivedRadio>,
    /// **Whether this decode lost the flight-controller configuration** (a v8 or older archive has
    /// no v9 section), since v9.
    ///
    /// `true` means [`Self::flight_controllers`] is empty because the file **could not say**, not
    /// because no body had a controller - the same distinction [`Self::environment_config_lost`]
    /// draws for the v8 section. A caller that resumes a flight scene is expected to treat `true`
    /// as "this archive cannot be trusted to reproduce who was flying".
    pub flight_controllers_lost: bool,
    /// **Whether this decode lost the radio sub-world** (a v8 or older archive has no v9 section),
    /// since v9.
    ///
    /// `true` means [`Self::radio`] is `None` because the file could not say, not because radio
    /// was disabled. Same distinction as [`Self::flight_controllers_lost`].
    pub radio_config_lost: bool,
}

/// Write statistics.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WorldArchiveStats {
    /// Bytes written to disk.
    pub bytes: usize,
}

/// Why a cold start (`CosmosWorld::restore_world`) failed.
///
/// Every variant is a "reject rather than guess" branch: guessing wrong quietly changes gravity or the body type, and the trajectory
/// just slowly diverges without an error.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum WorldStoreError {
    /// A non-solar-system body name from the archive does not exist in the current table (a different build).
    UnknownCelestialName(String),
    /// The integrator ordinal in the archive is unknown (the archive is newer than this program).
    UnknownIntegrator(u8),
    /// The rebuilt frame ids do not match the archive (the topology is inconsistent).
    FrameIdMismatch {
        /// The frame id in the archive.
        expected: u32,
        /// The frame id that was rebuilt.
        got: u32,
    },
    /// The rebuilt body handles do not match the archive.
    HandleMismatch {
        /// The (index, generation) in the archive.
        expected: (u32, u32),
        /// The (index, generation) that was rebuilt.
        got: (u32, u32),
    },
    /// The archive contains a SoftFrame body type, which the cosmos world never produces.
    UnsupportedBodyType,
    /// The celestial body id in the archive is unknown.
    UnknownCelestial(u8),
    /// A celestial source (or the central body) has no stable identity.
    ///
    /// It is a host-constructed `CelestialBody` that lives in neither the
    /// solar-system table nor the stellar/exoplanet tables, so the archive format
    /// has no spelling for it. Raised **before** encoding: writing such a record
    /// produced a file that no decoder accepts (the old encoder pushed an illegal
    /// `0xFF` kind), so the save claimed success while the file was permanently
    /// unreadable.
    UnnamedCelestial,
    /// The relativistic-correction ordinal in the archive is unknown.
    UnknownRelativistic(u8),
    /// The frame graph rejected the rebuild.
    Frame(crate::frames::FrameError),
    /// The arena capacity was rejected (over the limit or an illegal parameter).
    ArenaRejected {
        /// The max_bodies in the archive.
        max_bodies: u32,
        /// The max_commands in the archive.
        max_commands: u32,
    },
}

/// Sentinel meaning "this celestial has no solar-system id" (`0`..=9 are all legal
/// ids, so `0` cannot be reused for "unknown").
pub const CELESTIAL_ID_UNKNOWN: u8 = u8::MAX;

/// Kind of a non-solar-system body.
///
/// `CelestialBodyId` is a **closed enum** with only the 10 solar-system bodies; it cannot hold Proxima Centauri or
/// TRAPPIST-1 e. Stars and exoplanets each have their own `&'static CelestialBody` table
/// (`mps_formula::stellar_bodies` / `crate::exoplanets`), and the archive uses this enum to say
/// which table to look in.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum CelestialBodyKind {
    /// A nearby star (`mps_formula::stellar_bodies`).
    Stellar,
    /// An exoplanet (`crate::exoplanets`).
    Exoplanet,
}

impl CelestialBodyKind {
    /// Stable encoding used by the archive (**do not change these numbers**: changing them makes old archives unreadable).
    pub const fn code(self) -> u8 {
        match self {
            Self::Stellar => 0,
            Self::Exoplanet => 1,
        }
    }

    /// Restore from the archive byte; returns `None` for an unknown encoding.
    pub const fn from_code(code: u8) -> Option<Self> {
        match code {
            0 => Some(Self::Stellar),
            1 => Some(Self::Exoplanet),
            _ => None,
        }
    }
}

/// The **identity** of a celestial source: a solar-system id, or (kind + name).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CelestialIdentity {
    /// A solar-system body (the stable `CelestialBodyId` ordinal `0..=9`).
    Solar(u8),
    /// A non-solar-system body.
    Named(CelestialBodyKind, String),
}

/// Resolve the identity of a `&'static CelestialBody`.
///
/// First the solar-system table is compared **by address** (`get_celestial_body` always returns `&'static`),
/// then the star and planet tables are searched by address. If neither finds it, `None` is returned - which means this is a body
/// the **host constructed itself** that is in neither static table, and the archive cannot express it (see
/// [`WorldStoreError::UnnamedCelestial`]).
pub fn celestial_identity(
    body: &'static mps_formula::celestial_data::CelestialBody,
) -> Option<CelestialIdentity> {
    use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};

    let ids = [
        CelestialBodyId::Sun,
        CelestialBodyId::Mercury,
        CelestialBodyId::Venus,
        CelestialBodyId::Earth,
        CelestialBodyId::Moon,
        CelestialBodyId::Mars,
        CelestialBodyId::Jupiter,
        CelestialBodyId::Saturn,
        CelestialBodyId::Uranus,
        CelestialBodyId::Neptune,
    ];
    for id in ids {
        if std::ptr::eq(get_celestial_body(id), body) {
            return Some(CelestialIdentity::Solar(id as u8));
        }
    }
    // Star table: search by address (the name becomes the identity).
    if let Some(b) = mps_formula::stellar_bodies::stellar_bodies()
        .iter()
        .find(|b| std::ptr::eq(*b, body))
    {
        return Some(CelestialIdentity::Named(
            CelestialBodyKind::Stellar,
            b.name.to_owned(),
        ));
    }
    // Exoplanet table.
    if let Some(b) = crate::exoplanets::planet_bodies()
        .iter()
        .find(|b| std::ptr::eq(*b, body))
    {
        return Some(CelestialIdentity::Named(
            CelestialBodyKind::Exoplanet,
            b.name.to_owned(),
        ));
    }
    None
}

/// Fetch the `&'static CelestialBody` for an identity.
///
/// Returns `None` when it cannot be found (a name from the archive does not exist in the current table - usually a different build).
pub fn celestial_by_identity(
    identity: &CelestialIdentity,
) -> Option<&'static mps_formula::celestial_data::CelestialBody> {
    match identity {
        CelestialIdentity::Solar(id) => {
            mps_formula::celestial_data::celestial_body_id_from_u32(u32::from(*id))
                .map(mps_formula::celestial_data::get_celestial_body)
        }
        CelestialIdentity::Named(CelestialBodyKind::Stellar, name) => {
            mps_formula::stellar_bodies::stellar_body(name)
        }
        CelestialIdentity::Named(CelestialBodyKind::Exoplanet, name) => {
            crate::exoplanets::planet_body(name)
        }
    }
}

/// The world snapshot store.
#[derive(Clone, Debug)]
pub struct WorldStore {
    root: PathBuf,
}

/// The **stable ordinal** of `OrbitIntegration` (written into the archive).
///
/// Not `as u8`: an `enum`'s default discriminant is its **declaration order**, so inserting a new integrator would make every old
/// archive read the wrong integrator - the trajectory would advance at the wrong order with no number reporting an error. An explicit mapping turns
/// "what does a 2 in the archive actually mean" into a reviewable contract.
pub fn integrator_code(i: crate::world::OrbitIntegration) -> u8 {
    use crate::world::OrbitIntegration as I;
    match i {
        I::RapierForce => 0,
        I::Verlet => 1,
        I::Yoshida4 => 2,
        I::ForestRuth8 => 3,
        I::Yoshida4Kahan => 4,
        I::ForestRuth8Kahan => 5,
    }
}

/// Stable ordinal -> `OrbitIntegration`. An unknown ordinal returns `None` (no guessing a default).
pub fn integrator_from_code(code: u8) -> Option<crate::world::OrbitIntegration> {
    use crate::world::OrbitIntegration as I;
    Some(match code {
        0 => I::RapierForce,
        1 => I::Verlet,
        2 => I::Yoshida4,
        3 => I::ForestRuth8,
        4 => I::Yoshida4Kahan,
        5 => I::ForestRuth8Kahan,
        _ => return None,
    })
}

/// The **stable ordinal** of [`AtmosphereModel`] (written into the archive).
///
/// The numbers are the C `COSMOS_ATMOSPHERE_*` codes (`Earth = 0 … Jupiter = 3`), so a host that
/// selected the profile through `cosmos_world_set_atmosphere_model` reads back the model it set.
/// An explicit mapping rather than `as u8`, for the same reason as [`integrator_code`]: a variant
/// inserted into the enum must not silently re-label every stored file.
pub fn atmosphere_code(model: AtmosphereModel) -> u8 {
    match model {
        AtmosphereModel::Earth => 0,
        AtmosphereModel::Mars => 1,
        AtmosphereModel::Titan => 2,
        AtmosphereModel::Jupiter => 3,
    }
}

/// Stable ordinal -> [`AtmosphereModel`]. An unknown ordinal returns `None` (no guessing a default).
pub fn atmosphere_from_code(code: u8) -> Option<AtmosphereModel> {
    Some(match code {
        0 => AtmosphereModel::Earth,
        1 => AtmosphereModel::Mars,
        2 => AtmosphereModel::Titan,
        3 => AtmosphereModel::Jupiter,
        _ => return None,
    })
}

/// Whether a solar-activity triple can be **stored and read back**.
///
/// The acceptance rule is [`CosmosWorld::set_space_weather`](crate::world::CosmosWorld::set_space_weather)'s:
/// all three values finite, and the density multiplier `exp(alpha * (f107 - f107_ref))` finite and
/// positive, because it is multiplied straight into the density. Encode and decode both apply it,
/// so neither can produce a file whose weather would have to be dropped on load - a dropped
/// setting is exactly the "saved but not restored" loss this section exists to remove.
fn space_weather_representable(w: &SpaceWeather) -> bool {
    if !w.f107.is_finite() || !w.f107_ref.is_finite() || !w.alpha.is_finite() {
        return false;
    }
    let factor = (w.alpha * (w.f107 - w.f107_ref)).exp();
    factor.is_finite() && factor > 0.0
}

impl WorldStore {
    /// Set the root directory.
    pub fn new(root: impl Into<PathBuf>) -> Self {
        Self { root: root.into() }
    }

    /// Root directory.
    pub fn root(&self) -> &Path {
        &self.root
    }

    /// The default path of this world snapshot (deterministic).
    pub fn archive_path(&self, name: &str) -> Result<PathBuf> {
        if name.is_empty()
            || name.contains(['/', '\\'])
            || name.contains("..")
            || name.contains(['*', '?', ':', '"', '<', '>', '|'])
        {
            return Err(Error::new(
                ErrorKind::InvalidInput,
                "world archive name must be a plain file stem",
            ));
        }
        Ok(self.root.join(format!("{name}.{WORLD_ARCHIVE_EXT}")))
    }

    /// **Write** to an **absolute path** given by the caller (a missing directory is created).
    pub fn save_archive_to(
        &self,
        path: &Path,
        archive: &WorldArchive,
    ) -> Result<WorldArchiveStats> {
        crate::domain_store::DomainStore::ensure_absolute(path)?;
        let bytes = encode_world(archive)?;
        write_atomically(path, &bytes)?;
        Ok(WorldArchiveStats { bytes: bytes.len() })
    }

    /// Read back from an **absolute path**.
    pub fn load_archive_from(&self, path: &Path) -> Result<WorldArchive> {
        crate::domain_store::DomainStore::ensure_absolute(path)?;
        decode_world(&fs::read(path)?)
    }

    /// Write into the root directory under a name.
    pub fn save(&self, name: &str, archive: &WorldArchive) -> Result<WorldArchiveStats> {
        let path = self.archive_path(name)?;
        self.save_archive_to(&path, archive)
    }

    /// Read back from the root directory by name.
    pub fn load(&self, name: &str) -> Result<WorldArchive> {
        let path = self.archive_path(name)?;
        self.load_archive_from(&path)
    }
}

/// Encode a world archive.
///
/// Returns `InvalidData` when the archive contains a source this format cannot
/// express (see [`WorldArchive::central_body`] and [`ArchivedCelestial`]). Writing
/// such a file would produce bytes that **no** decoder accepts — the save would
/// report success while the file is permanently unreadable — so the encoder
/// refuses before a single byte reaches the disk.
fn encode_world(a: &WorldArchive) -> Result<Vec<u8>> {
    let mut body = Vec::new();
    put_varint(&mut body, zigzag_i64(a.timestamp));

    // --- config ---
    put_f64(&mut body, a.dt);
    put_vec3(&mut body, a.gravity);
    put_varint(&mut body, a.solver_iterations as u64);
    put_varint(&mut body, a.ccd_substeps as u64);
    put_f64(&mut body, a.n_body_softening_sq);
    body.push(a.integrator);
    put_varint(&mut body, a.verlet_substeps as u64);

    // --- frames ---
    let mut frames: Vec<&ArchivedFrame> = a.frames.iter().collect();
    frames.sort_by_key(|f| f.id.index());
    put_varint(&mut body, frames.len() as u64);
    let mut prev = 0u64;
    for f in frames {
        let cur = f.id.index() as u64;
        put_varint(&mut body, cur.saturating_sub(prev));
        prev = cur;
        put_varint(&mut body, f.parent.map_or(0, |p| p.index() as u64 + 1));
        put_varint(&mut body, f.level.map_or(0, |l| l.rank() as u64 + 1));

        let mut flags = 0u8;
        if f.origin != Offset::ZERO {
            flags |= F_ORIGIN;
        }
        if f.rotation != Rotation::IDENTITY {
            flags |= F_ROTATION;
        }
        if f.omega != Vector::ZERO {
            flags |= F_OMEGA;
        }
        if f.name.as_deref().is_some_and(|s| !s.is_empty()) {
            flags |= F_NAME;
        }
        if f.sector.is_some() {
            flags |= F_SECTOR;
        }
        if f.domain.is_some() {
            flags |= F_DOMAIN;
        }
        if f.anchor.is_some() {
            flags |= F_ANCHOR;
        }
        body.push(flags);
        if flags & F_ORIGIN != 0 {
            put_vec3(&mut body, f.origin.to_vector());
        }
        if flags & F_ROTATION != 0 {
            put_f64(&mut body, f.rotation.x);
            put_f64(&mut body, f.rotation.y);
            put_f64(&mut body, f.rotation.z);
            put_f64(&mut body, f.rotation.w);
        }
        if flags & F_OMEGA != 0 {
            put_vec3(&mut body, f.omega);
        }
        if let Some((idx, edge)) = &f.sector {
            put_i128(&mut body, idx.x);
            put_i128(&mut body, idx.y);
            put_i128(&mut body, idx.z);
            put_varint(&mut body, *edge as u64);
        }
        if let Some((bytes, edge)) = &f.domain {
            body.extend_from_slice(bytes);
            put_varint(&mut body, *edge as u64);
        }
        if let Some(name) = f.name.as_deref().filter(|s| !s.is_empty()) {
            put_str(&mut body, name);
        }
        if let Some(anchor) = &f.anchor {
            // Appended at the end so a frame without an anchor stays byte-identical to a v6 record,
            // and length-prefixed so a future coordinate kind stays decodable by this reader.
            let mut encoded = Vec::new();
            anchor.encode(&mut encoded);
            put_varint(&mut body, encoded.len() as u64);
            body.extend_from_slice(&encoded);
        }
    }

    // --- bodies ---
    let mut bodies: Vec<&ArchivedBody> = a.bodies.iter().collect();
    bodies.sort_by_key(|b| b.handle.into_raw_parts());
    put_varint(&mut body, bodies.len() as u64);
    let mut prev_idx = 0u64;
    for b in bodies {
        let (idx, generation) = b.handle.into_raw_parts();
        let cur = idx as u64;
        put_varint(&mut body, cur.saturating_sub(prev_idx));
        prev_idx = cur;
        put_varint(&mut body, generation as u64);

        let mut flags = 0u8;
        if b.angular_velocity != Vector::ZERO {
            flags |= B_ANGVEL;
        }
        // Orientation (v3). For the identity quaternion `w == 1` and `x == y == z == 0`, so the vast majority of bodies
        // do not pay those 32 bytes. It **must** be stored: otherwise every restored body is "upright", while a rigid body's
        // inertia is anisotropic, so the J2 torque, the illuminated area and pointing are all computed from a wrong orientation -
        // this kind of error turns no numeric assertion red, it only makes trajectories slowly diverge.
        if b.rotation != Rotation::IDENTITY {
            flags |= B_ROTATION;
        }
        body.push(body_type_code(b.body_type));
        body.push(flags);
        // definition
        put_f64(&mut body, b.mass);
        put_vec3(&mut body, b.principal_inertia);
        put_f64(&mut body, b.gravity_scale);
        put_f64(&mut body, b.linear_damping);
        put_f64(&mut body, b.angular_damping);
        put_vec3(&mut body, b.local_com);
        // state
        put_varint(&mut body, b.frame.map_or(0, |f| f.index() as u64 + 1));
        put_vec3(&mut body, b.position.to_vector());
        put_vec3(&mut body, b.velocity);
        if flags & B_ANGVEL != 0 {
            put_vec3(&mut body, b.angular_velocity);
        }
        if flags & B_ROTATION != 0 {
            put_quat(&mut body, b.rotation);
        }
    }

    // --- n-body gravity sources ---
    put_varint(&mut body, a.n_body.len() as u64);
    for n in &a.n_body {
        let (idx, generation) = n.handle.into_raw_parts();
        put_varint(&mut body, idx as u64);
        put_varint(&mut body, generation as u64);
        put_f64(&mut body, n.gm);
        put_varint(&mut body, n.points.len() as u64);
        for (offset, gm) in &n.points {
            put_vec3(&mut body, *offset);
            put_f64(&mut body, *gm);
        }
        put_f64(&mut body, n.bounding_radius);
        put_f64(&mut body, n.near_field_factor);
    }

    // --- celestial sources ---
    put_varint(&mut body, a.celestials.len() as u64);
    for c in &a.celestials {
        body.push(c.body_id);
        // Non-solar-system body: `body_id == CELESTIAL_ID_UNKNOWN`, immediately followed by kind + name.
        //
        // **The only criterion is `body_id`**, which keeps encoding and decoding strictly symmetric: on seeing
        // `CELESTIAL_ID_UNKNOWN` the decoder must read kind + name; otherwise it reads not one byte more.
        // The write format for solar-system bodies is exactly that of v4, so v4 archives stay readable.
        //
        // A "nameless body" with no name (one the host constructed itself, in neither static table) is
        // **rejected outright** on the encoding side: previously an illegal kind `0xFF` was written, so the decoder necessarily reported
        // a corrupt `celestial_body_kind` - `cosmos_world_save` returned success while the file could never be read
        // back. Better to fail the save than to produce an archive that cannot be read.
        if c.body_id == CELESTIAL_ID_UNKNOWN {
            let (Some(kind), Some(name)) = (&c.body_kind, &c.body_name) else {
                return Err(unrepresentable(
                    "a celestial source has no stable identity (unknown body id and no \
                     kind/name); the archive format cannot express it",
                ));
            };
            body.push(kind.code());
            put_str(&mut body, name);
        }
        put_vec3(&mut body, c.position);
        put_varint(&mut body, c.frame.map_or(0, |f| f.index() as u64 + 1));
        put_varint(&mut body, c.max_sh_degree as u64);
        body.push(u8::from(c.enabled));
        body.push(c.j_zonal_n);
        for z in &c.j_zonal {
            put_f64(&mut body, *z);
        }
    }

    // --- domain registry (including the loaded state) ---
    put_varint(&mut body, a.domains.len() as u64);
    for d in &a.domains {
        put_varint(&mut body, d.frame.index() as u64);
        body.push(u8::from(d.loaded));
    }

    // --- physical environment config (section added in v4) ---
    put_vec3(&mut body, a.sun_position);
    // Central body identity (v6): the same shape as the celestial-source table
    // above, so both decode paths stay symmetric — `varint present_plus1`, then
    // `u8 body_id`, with a kind byte + name only for `CELESTIAL_ID_UNKNOWN`.
    //
    // v4/v5 wrote a bare solar-system id here, which cannot name a nearby star or
    // an exoplanet: those were saved with `CELESTIAL_ID_UNKNOWN` and could never
    // be read back.
    put_central_body(&mut body, a.central_body.as_ref())?;
    body.push(u8::from(a.adaptive_substeps));
    put_f64(&mut body, a.adaptive_tolerance);
    body.push(a.relativistic_correction);

    // --- shared arena capacity (section added in v2) ---
    match a.arena {
        Some((bodies, commands)) => {
            body.push(1);
            put_varint(&mut body, bodies as u64);
            put_varint(&mut body, commands as u64);
        }
        None => body.push(0),
    }

    // --- declared body classes (section added in v7) ---
    //
    // Same idiom as the domain archive: the body records themselves stay untouched, and only the
    // bodies the host actually classified are written here. An unclassified world therefore costs
    // two bytes (flag + zero count), and a v6 reader that stops after the arena section loses
    // nothing it knew about.
    body.push(BODY_CLASS_SECTION_PRESENT);
    let mut classed: Vec<&ArchivedBody> = a.bodies.iter().filter(|b| b.class.is_some()).collect();
    classed.sort_by_key(|b| b.handle.into_raw_parts());
    put_varint(&mut body, classed.len() as u64);
    let mut prev_class = 0u64;
    for b in classed {
        let (index, generation) = b.handle.into_raw_parts();
        put_varint(&mut body, (index as u64).saturating_sub(prev_class));
        prev_class = index as u64;
        put_varint(&mut body, generation as u64);
        let class = b.class.expect("filtered to classified bodies");
        body.push(class.tag());
        match class {
            crate::body_role::BodyClass::Star { system }
            | crate::body_role::BodyClass::Comet { system }
            | crate::body_role::BodyClass::Asteroid { system } => {
                put_varint(&mut body, system.index() as u64 + 1);
            }
            crate::body_role::BodyClass::Planet { system, class } => {
                put_varint(&mut body, system.index() as u64 + 1);
                // P-type (barycentre) planets need no extra byte: the tag already says which it is.
                if let crate::star_system::PlanetClass::SingleStar { star } = class {
                    put_varint(&mut body, star as u64);
                }
            }
            crate::body_role::BodyClass::Satellite { primary } => {
                put_varint(&mut body, primary.index() as u64 + 1);
            }
        }
    }

    // --- environment configuration (section added in v8) ---
    //
    // Appended after the v7 tail, so every v1..v7 archive keeps exactly the bytes it always wrote:
    // a reader that stops after the class section sees the file it knew. The presence flag is
    // written unconditionally (like the class section's) so a v8 reader never has to guess whether
    // a missing count means "nothing configured" or "an older writer".
    if let Some(w) = &a.space_weather
        && !space_weather_representable(w)
    {
        // Refused **before** any byte reaches the disk, exactly like an unnameable celestial
        // source above: `decode_world` applies the same rule, so writing such a triple would
        // produce a file that no reader accepts - the save would claim success and the setting
        // would be gone for good.
        return Err(unrepresentable(
            "space weather is not a setting the world accepts (a non-finite F10.7 / reference \
             flux / alpha, or a density multiplier that is not finite and positive)",
        ));
    }
    body.push(ENVIRONMENT_SECTION_PRESENT);
    let mut configured: Vec<&ArchivedPerturbation> = a.perturbations.iter().collect();
    configured.sort_by_key(|p| p.handle.into_raw_parts());
    put_varint(&mut body, configured.len() as u64);
    let mut prev_cfg = 0u64;
    for p in configured {
        let (index, generation) = p.handle.into_raw_parts();
        put_varint(&mut body, (index as u64).saturating_sub(prev_cfg));
        prev_cfg = index as u64;
        put_varint(&mut body, generation as u64);
        put_perturbation(&mut body, &p.config);
    }
    match &a.space_weather {
        Some(w) => {
            body.push(1);
            put_f64(&mut body, w.f107);
            put_f64(&mut body, w.f107_ref);
            put_f64(&mut body, w.alpha);
        }
        None => body.push(0),
    }
    match a.atmosphere_model {
        Some(model) => {
            body.push(1);
            body.push(atmosphere_code(model));
        }
        None => body.push(0),
    }

    // --- flight controllers (section added in v9) ---
    //
    // Appended after the v8 tail, so every v1..v8 archive keeps exactly the bytes it always wrote.
    // The presence flag is written unconditionally (like the two sections above), so a v9 reader
    // can tell "the writer had no controllers" (present + count 0) from "an older writer" (no
    // section at all, which `flight_controllers_lost` reports).
    body.push(FLIGHT_SECTION_PRESENT);
    let mut controllers: Vec<&ArchivedFlightController> = a.flight_controllers.iter().collect();
    controllers.sort_by_key(|c| c.handle.into_raw_parts());
    put_varint(&mut body, controllers.len() as u64);
    let mut prev_ctrl = 0u64;
    for c in controllers {
        // Refused **before** any byte reaches the disk, like space weather above: the decoder
        // applies the same domain check, so writing such a controller would produce a file that no
        // reader accepts - the save would claim success and the aircraft would be gone for good.
        if !c.config.valid() {
            return Err(unrepresentable(
                "a flight controller holds a configuration the flight model refuses; the archive \
                 cannot express it",
            ));
        }
        let (index, generation) = c.handle.into_raw_parts();
        put_varint(&mut body, (index as u64).saturating_sub(prev_ctrl));
        prev_ctrl = index as u64;
        put_varint(&mut body, generation as u64);
        put_flight_config(&mut body, &c.config);
    }

    // --- radio sub-world (section added in v9) ---
    //
    // `enabled` is its own byte rather than "the section is present": a radio-disabled world still
    // writes `present + 0`, which keeps "disabled" apart from "the file could not say".
    body.push(RADIO_SECTION_PRESENT);
    match &a.radio {
        None => body.push(0),
        Some(radio) => {
            body.push(1);
            // A non-finite / non-positive speed would be silently replaced by the default in
            // `RadioWorld::set_wave_speed`, i.e. the restore would fly a different propagation
            // speed than the saved world. Refuse it here; the decoder applies the same rule.
            if !radio.wave_speed.is_finite() || radio.wave_speed <= 0.0 {
                return Err(unrepresentable(
                    "the radio wave speed is not finite and positive; the archive cannot express \
                     it",
                ));
            }
            put_f64(&mut body, radio.wave_speed);
            put_varint(&mut body, radio.nodes.len() as u64);
            for node in &radio.nodes {
                put_radio_node(&mut body, node)?;
            }
            let mut reflectors: Vec<&ArchivedReflector> = radio.reflectors.iter().collect();
            reflectors.sort_by_key(|r| r.handle.into_raw_parts());
            put_varint(&mut body, reflectors.len() as u64);
            let mut prev_refl = 0u64;
            for r in reflectors {
                // Same rule as the nodes: an `f64` the decoder would have to reject is refused at
                // save time instead of producing an unreadable file.
                if !r.radius.is_finite() {
                    return Err(unrepresentable(
                        "a radio reflector radius is not finite; the archive cannot express it",
                    ));
                }
                let (index, generation) = r.handle.into_raw_parts();
                put_varint(&mut body, (index as u64).saturating_sub(prev_refl));
                prev_refl = index as u64;
                put_varint(&mut body, generation as u64);
                put_f64(&mut body, r.radius);
            }
        }
    }

    let mut out = Vec::with_capacity(body.len() + 15);
    out.extend_from_slice(&WORLD_ARCHIVE_MAGIC.to_le_bytes());
    out.extend_from_slice(&WORLD_ARCHIVE_VERSION.to_le_bytes());
    out.push(0);
    let at = out.len();
    out.extend_from_slice(&[0u8; 8]);
    out.extend_from_slice(&body);
    let sum = fnv1a64(&body);
    out[at..at + 8].copy_from_slice(&sum.to_le_bytes());
    Ok(out)
}

/// The archive cannot express something the world contains.
///
/// `InvalidData` (not `InvalidInput`, which the path checks own): the input is a
/// well-formed world, it is the *format* that has no encoding for it. Callers
/// distinguish the two so the host does not go looking for a bad path.
fn unrepresentable(what: &'static str) -> Error {
    Error::new(ErrorKind::InvalidData, what)
}

/// Write one body's environment configuration in the v8 layout.
///
/// The six `bool` switches are packed into one `switch_bits` byte and the twelve scalars follow
/// **in `PerturbationConfig`'s declaration order**, unconditionally. Nothing is elided against a
/// default value: a reader therefore never has to know which default a file was written with, and
/// changing a default in `world.rs` cannot change what an existing archive means.
fn put_perturbation(out: &mut Vec<u8>, c: &PerturbationConfig) {
    let mut bits = 0u8;
    if c.enable_drag {
        bits |= P_DRAG;
    }
    if c.enable_solar {
        bits |= P_SOLAR;
    }
    if c.enable_solar_wind {
        bits |= P_SOLAR_WIND;
    }
    if c.enable_dynamical_friction {
        bits |= P_DYNAMICAL_FRICTION;
    }
    if c.enable_eclipse {
        bits |= P_ECLIPSE;
    }
    if c.enable_tidal {
        bits |= P_TIDAL;
    }
    out.push(bits);
    for v in [
        c.drag_coefficient,
        c.area,
        c.reflectivity,
        c.optical_area,
        c.solar_wind_proton_density,
        c.solar_wind_speed,
        c.solar_wind_area,
        c.friction_background_density,
        c.friction_coulomb_log,
        c.love_number_k2,
        c.tidal_q,
        c.tidal_radius,
    ] {
        put_f64(out, v);
    }
}

/// Read the record [`put_perturbation`] wrote; `None` on any structural problem.
///
/// Split out of [`decode_world`] only because the twelve-field record is long: the "is this
/// archive still coherent" checks are the same ones the surrounding code does (unknown flag bits,
/// a non-finite `f64`), and the caller turns `None` into an `InvalidData` with the section name.
fn get_perturbation(body: &[u8], pos: &mut usize) -> Option<PerturbationConfig> {
    let bits = *body.get(*pos)?;
    *pos += 1;
    if bits & !P_SWITCH_KNOWN != 0 {
        return None;
    }
    let mut scalars = [0.0f64; 12];
    for s in scalars.iter_mut() {
        let v = get_f64(body, pos)?;
        // Every scalar has to be finite for the same reason the other `f64` fields do: a NaN drag
        // coefficient goes straight into the acceleration and poisons the integration state.
        if !v.is_finite() {
            return None;
        }
        *s = v;
    }
    // Destructured in the encoding order, so a reordered struct field cannot silently re-label
    // the stored values.
    let [
        drag_coefficient,
        area,
        reflectivity,
        optical_area,
        solar_wind_proton_density,
        solar_wind_speed,
        solar_wind_area,
        friction_background_density,
        friction_coulomb_log,
        love_number_k2,
        tidal_q,
        tidal_radius,
    ] = scalars;
    Some(PerturbationConfig {
        drag_coefficient,
        area,
        enable_drag: bits & P_DRAG != 0,
        reflectivity,
        optical_area,
        enable_solar: bits & P_SOLAR != 0,
        solar_wind_proton_density,
        solar_wind_speed,
        solar_wind_area,
        enable_solar_wind: bits & P_SOLAR_WIND != 0,
        friction_background_density,
        friction_coulomb_log,
        enable_dynamical_friction: bits & P_DYNAMICAL_FRICTION != 0,
        enable_eclipse: bits & P_ECLIPSE != 0,
        enable_tidal: bits & P_TIDAL != 0,
        love_number_k2,
        tidal_q,
        tidal_radius,
    })
}

/// Read one finite `f64` from a record; `None` on truncation or a non-finite value.
///
/// The v9 records (flight configuration, radio nodes) are made of many scalars, so the rule the
/// surrounding `takef!` macro applies inline is factored out once: every `f64` has to be finite,
/// because a NaN / infinity goes straight into the physics (a NaN rotor speed makes every flight
/// step refuse, a NaN node position poisons the arrival schedule).
fn get_finite_f64(body: &[u8], pos: &mut usize) -> Option<f64> {
    let v = get_f64(body, pos)?;
    v.is_finite().then_some(v)
}

/// Write one rotor in the v9 layout (declaration order of [`RotorParams`]).
fn put_rotor(out: &mut Vec<u8>, r: &RotorParams) {
    put_f64(out, r.radius);
    put_varint(out, r.n_blades as u64);
    put_f64(out, r.chord);
    put_f64(out, r.hinge_offset);
    put_f64(out, r.lift_slope);
    put_f64(out, r.zero_lift_alpha);
    put_f64(out, r.profile_cd0);
    put_f64(out, r.cd_k);
}

/// Read one rotor written by [`put_rotor`]; `None` on truncation or a non-finite scalar.
fn get_rotor(body: &[u8], pos: &mut usize) -> Option<RotorParams> {
    Some(RotorParams {
        radius: get_finite_f64(body, pos)?,
        n_blades: u32::try_from(get_varint(body, pos)?).ok()?,
        chord: get_finite_f64(body, pos)?,
        hinge_offset: get_finite_f64(body, pos)?,
        lift_slope: get_finite_f64(body, pos)?,
        zero_lift_alpha: get_finite_f64(body, pos)?,
        profile_cd0: get_finite_f64(body, pos)?,
        cd_k: get_finite_f64(body, pos)?,
    })
}

/// Write one flight controller's configuration in the v9 layout.
///
/// Field order is [`FlightConfig`]'s declaration order (rotor, tail rotor, then the scalars), and
/// every field is written unconditionally: nothing is elided against a default, so changing a
/// default can never change what an existing archive means. The body handle is written by the
/// caller, together with the index delta of the record.
fn put_flight_config(out: &mut Vec<u8>, c: &FlightConfig) {
    put_rotor(out, &c.rotor);
    put_rotor(out, &c.tail_rotor);
    put_f64(out, c.rotor_omega);
    put_f64(out, c.flat_plate_area);
    put_f64(out, c.tail_boom);
    put_f64(out, c.dt);
    put_varint(out, c.stations as u64);
    put_f64(out, c.air_density);
    put_f64(out, c.gravity);
}

/// Read the record [`put_flight_config`] wrote; `None` on any structural or domain problem.
///
/// The configuration has to pass [`FlightConfig::valid`] as well: `flight_controller_create`
/// refuses an out-of-domain one, so accepting it here would hand `restore_world` a record it can
/// only drop - the "saved but not restored" loss this section exists to remove.
fn get_flight_config(body: &[u8], pos: &mut usize) -> Option<FlightConfig> {
    let config = FlightConfig {
        rotor: get_rotor(body, pos)?,
        tail_rotor: get_rotor(body, pos)?,
        rotor_omega: get_finite_f64(body, pos)?,
        flat_plate_area: get_finite_f64(body, pos)?,
        tail_boom: get_finite_f64(body, pos)?,
        dt: get_finite_f64(body, pos)?,
        stations: u32::try_from(get_varint(body, pos)?).ok()?,
        air_density: get_finite_f64(body, pos)?,
        gravity: get_finite_f64(body, pos)?,
    };
    config.valid().then_some(config)
}

/// Write one transceiver in the v9 layout (declaration order of [`RadioNode`]).
fn put_radio_node(out: &mut Vec<u8>, node: &ArchivedRadioNode) -> Result<()> {
    put_varint(out, node.id);
    put_vec3(out, node.pos);
    put_vec3(out, node.vel);
    put_vec3(out, node.dir);
    for v in [
        node.frequency,
        node.power,
        node.sensitivity,
        node.rx_gain,
        node.tx_gain,
        node.beam_angle,
        node.rx_beam_angle,
    ] {
        // Refused at save time rather than written and rejected by the decoder: a file the reader
        // always errors on is exactly what the encoder's `Result` exists to prevent.
        if !v.is_finite() {
            return Err(unrepresentable(
                "a radio transceiver field is not finite; the archive cannot express it",
            ));
        }
        put_f64(out, v);
    }
    match node.owner_body {
        Some(owner) => {
            out.push(1);
            put_varint(out, owner);
        }
        None => out.push(0),
    }
    Ok(())
}

/// Read the record [`put_radio_node`] wrote; `None` on any structural problem.
fn get_radio_node(body: &[u8], pos: &mut usize) -> Option<ArchivedRadioNode> {
    let id = get_varint(body, pos)?;
    let pos_v = Vector::new(
        get_finite_f64(body, pos)?,
        get_finite_f64(body, pos)?,
        get_finite_f64(body, pos)?,
    );
    let vel = Vector::new(
        get_finite_f64(body, pos)?,
        get_finite_f64(body, pos)?,
        get_finite_f64(body, pos)?,
    );
    let dir = Vector::new(
        get_finite_f64(body, pos)?,
        get_finite_f64(body, pos)?,
        get_finite_f64(body, pos)?,
    );
    let frequency = get_finite_f64(body, pos)?;
    let power = get_finite_f64(body, pos)?;
    let sensitivity = get_finite_f64(body, pos)?;
    let rx_gain = get_finite_f64(body, pos)?;
    let tx_gain = get_finite_f64(body, pos)?;
    let beam_angle = get_finite_f64(body, pos)?;
    let rx_beam_angle = get_finite_f64(body, pos)?;
    let owner_body = match body.get(*pos) {
        Some(0) => {
            *pos += 1;
            None
        }
        Some(1) => {
            *pos += 1;
            Some(get_varint(body, pos)?)
        }
        _ => return None,
    };
    Some(ArchivedRadioNode {
        id,
        pos: pos_v,
        vel,
        dir,
        frequency,
        power,
        sensitivity,
        rx_gain,
        tx_gain,
        beam_angle,
        rx_beam_angle,
        owner_body,
    })
}

/// Write the central-body identity in the v6 layout (`None` = one `0` byte).
fn put_central_body(out: &mut Vec<u8>, identity: Option<&CelestialIdentity>) -> Result<()> {
    let Some(identity) = identity else {
        put_varint(out, 0);
        return Ok(());
    };
    put_varint(out, 1);
    match identity {
        CelestialIdentity::Solar(id) => {
            // A solar id that is not one of the 10 known bodies has no encoding:
            // writing it would make the file load-fail forever (see `restore_world`).
            if mps_formula::celestial_data::celestial_body_id_from_u32(u32::from(*id)).is_none() {
                return Err(unrepresentable(
                    "central body is a solar-system id outside the known body table",
                ));
            }
            out.push(*id);
        }
        CelestialIdentity::Named(kind, name) => {
            out.push(CELESTIAL_ID_UNKNOWN);
            out.push(kind.code());
            put_str(out, name);
        }
    }
    Ok(())
}

fn corrupt(what: &'static str) -> Error {
    Error::new(ErrorKind::InvalidData, what)
}

/// Decode a world snapshot. Any structural problem returns `InvalidData` (no panic, no half a world).
pub fn decode_world(bytes: &[u8]) -> Result<WorldArchive> {
    if bytes.len() < 15 {
        return Err(corrupt("world archive is truncated (header)"));
    }
    if u32::from_le_bytes(bytes[0..4].try_into().unwrap()) != WORLD_ARCHIVE_MAGIC {
        return Err(corrupt("not a world archive (bad magic)"));
    }
    let version = u16::from_le_bytes(bytes[4..6].try_into().unwrap());
    // A range rather than equality: **a new program must be able to read old archives** (new fields are optional), and an old program must reject new ones
    // (a missing field cannot be filled in). An equality check would make every added field invalidate all old archives.
    if !(WORLD_ARCHIVE_MIN_VERSION..=WORLD_ARCHIVE_VERSION).contains(&version) {
        return Err(corrupt("unsupported world archive version"));
    }
    let stored = u64::from_le_bytes(bytes[7..15].try_into().unwrap());
    let body = &bytes[15..];
    if fnv1a64(body) != stored {
        return Err(corrupt("world archive checksum mismatch"));
    }

    let mut pos = 0usize;
    macro_rules! take {
        ($what:literal) => {
            get_varint(body, &mut pos).ok_or_else(|| corrupt($what))?
        };
    }
    macro_rules! takef {
        ($what:literal) => {{
            let v = get_f64(body, &mut pos).ok_or_else(|| corrupt($what))?;
            // **Every f64 has to be finite**: a NaN mass turns `MassProperties` into
            // NaN, and a NaN position goes straight into the physics. A NaN on an in-frame body is caught by `FrameScope`,
            // but a body **without a frame** goes through `set_translation` unopposed.
            if !v.is_finite() {
                return Err(corrupt($what));
            }
            v
        }};
    }
    macro_rules! takev3 {
        ($what:literal) => {{ Vector::new(takef!($what), takef!($what), takef!($what)) }};
    }
    let timestamp = unzigzag_i64(take!("timestamp"));
    let dt = takef!("dt");
    let gravity = takev3!("gravity");
    let solver_iterations =
        u32::try_from(take!("solver_iterations")).map_err(|_| corrupt("solver_iterations"))?;
    let ccd_substeps = u32::try_from(take!("ccd_substeps")).map_err(|_| corrupt("ccd_substeps"))?;
    let n_body_softening_sq = takef!("softening");
    let integrator = *body.get(pos).ok_or_else(|| corrupt("integrator"))?;
    pos += 1;
    let verlet_substeps =
        u32::try_from(take!("verlet_substeps")).map_err(|_| corrupt("verlet_substeps"))?;

    let frame_count = usize::try_from(take!("frame_count")).map_err(|_| corrupt("frame_count"))?;
    let mut frames = Vec::with_capacity(frame_count.min(4096));
    let mut id = 0u64;
    for _ in 0..frame_count {
        id = id
            .checked_add(take!("frame_id_delta"))
            .ok_or_else(|| corrupt("frame_id_delta"))?;
        let id = FrameId::from_index(u32::try_from(id).map_err(|_| corrupt("frame_id_delta"))?);
        let parent_raw = take!("frame_parent");
        let parent = if parent_raw == 0 {
            None
        } else {
            Some(FrameId::from_index(
                u32::try_from(parent_raw - 1).map_err(|_| corrupt("frame_parent"))?,
            ))
        };
        let level_raw = take!("frame_level");
        let level = if level_raw == 0 {
            None
        } else {
            Some(
                FrameLevel::from_rank(
                    u8::try_from(level_raw - 1).map_err(|_| corrupt("frame_level"))?,
                )
                .ok_or_else(|| corrupt("frame_level"))?,
            )
        };
        let flags = *body.get(pos).ok_or_else(|| corrupt("frame_flags"))?;
        pos += 1;
        // The anchor bit only exists from v7: a v6 file that sets it is claiming a field its own
        // version says cannot be there, so treat it as corruption instead of guessing a length.
        let known = if version >= 7 {
            F_KNOWN
        } else {
            F_KNOWN & !F_ANCHOR
        };
        if flags & !known != 0 {
            return Err(corrupt("unknown frame flag bits"));
        }
        let origin = if flags & F_ORIGIN != 0 {
            Offset::from_vector(takev3!("origin"))
        } else {
            Offset::ZERO
        };
        let rotation = if flags & F_ROTATION != 0 {
            Rotation::from_xyzw(
                takef!("rotation"),
                takef!("rotation"),
                takef!("rotation"),
                takef!("rotation"),
            )
        } else {
            Rotation::IDENTITY
        };
        let omega = if flags & F_OMEGA != 0 {
            takev3!("omega")
        } else {
            Vector::ZERO
        };
        let sector = if flags & F_SECTOR != 0 {
            let x = get_i128(body, &mut pos).ok_or_else(|| corrupt("sector.x"))?;
            let y = get_i128(body, &mut pos).ok_or_else(|| corrupt("sector.y"))?;
            let z = get_i128(body, &mut pos).ok_or_else(|| corrupt("sector.z"))?;
            let e =
                u32::try_from(take!("sector_edge_exp")).map_err(|_| corrupt("sector_edge_exp"))?;
            // The semantic bound is checked **at decode time**, not left to set_sector: that setter returns
            // false, and a caller dropping the return value ends up "silently losing identity". Reporting
            // InvalidData here also locates the problem as "which section of the file is broken".
            if e > crate::sector::MAX_EDGE_EXP {
                return Err(corrupt("sector_edge_exp out of range"));
            }
            let index = SectorIndex::new(x, y, z);
            if !index.is_representable() {
                return Err(corrupt("sector index is not representable"));
            }
            Some((index, e))
        } else {
            None
        };
        let domain = if flags & F_DOMAIN != 0 {
            let end = pos.checked_add(96).ok_or_else(|| corrupt("domain_index"))?;
            let mut idx = [0u8; 96];
            idx.copy_from_slice(body.get(pos..end).ok_or_else(|| corrupt("domain_index"))?);
            pos = end;
            let e =
                u32::try_from(take!("domain_edge_exp")).map_err(|_| corrupt("domain_edge_exp"))?;
            if e > crate::sector::MAX_EDGE_EXP {
                return Err(corrupt("domain_edge_exp out of range"));
            }
            Some((idx, e))
        } else {
            None
        };
        let name = if flags & F_NAME != 0 {
            Some(get_str(body, &mut pos).ok_or_else(|| corrupt("frame_name"))?)
        } else {
            None
        };
        // v7: the exact anchor, last in the record so an anchor-free frame stays byte-identical to v6.
        let anchor = if flags & F_ANCHOR != 0 {
            let len = usize::try_from(take!("anchor_len")).map_err(|_| corrupt("anchor_len"))?;
            let end = pos.checked_add(len).ok_or_else(|| corrupt("anchor_len"))?;
            let slice = body.get(pos..end).ok_or_else(|| corrupt("anchor"))?;
            pos = end;
            Some(
                crate::storage::StoredCoord::decode(slice)
                    .map_err(|_| corrupt("anchor is not a well-formed coordinate"))?,
            )
        } else {
            None
        };
        frames.push(ArchivedFrame {
            id,
            parent,
            level,
            name,
            origin,
            rotation,
            omega,
            sector,
            domain,
            anchor,
        });
    }

    let body_count = usize::try_from(take!("body_count")).map_err(|_| corrupt("body_count"))?;
    let mut bodies = Vec::with_capacity(body_count.min(1 << 16));
    let mut idx = 0u64;
    for _ in 0..body_count {
        idx = idx
            .checked_add(take!("body_idx_delta"))
            .ok_or_else(|| corrupt("body_idx_delta"))?;
        let generation =
            u32::try_from(take!("body_generation")).map_err(|_| corrupt("body_generation"))?;
        let type_code = *body.get(pos).ok_or_else(|| corrupt("body_type"))?;
        pos += 1;
        let body_type = body_type_from(type_code).ok_or_else(|| corrupt("body_type"))?;
        let flags = *body.get(pos).ok_or_else(|| corrupt("body_flags"))?;
        pos += 1;
        if flags & !B_KNOWN != 0 {
            return Err(corrupt("unknown body flag bits"));
        }
        let mass = takef!("mass");
        let principal_inertia = takev3!("principal_inertia");
        let gravity_scale = takef!("gravity_scale");
        let linear_damping = takef!("linear_damping");
        let angular_damping = takef!("angular_damping");
        let local_com = takev3!("local_com");
        let frame_raw = take!("body_frame");
        let frame = if frame_raw == 0 {
            None
        } else {
            Some(FrameId::from_index(
                u32::try_from(frame_raw - 1).map_err(|_| corrupt("body_frame"))?,
            ))
        };
        let position = Position::from_vector(takev3!("position"));
        let velocity = takev3!("velocity");
        let angular_velocity = if flags & B_ANGVEL != 0 {
            takev3!("angular_velocity")
        } else {
            Vector::ZERO
        };
        // v3: orientation. Old archives (v1/v2) lack this bit -> the identity quaternion (upright), matching what actually
        // happened then (it really was not stored, and restoring gave an upright body).
        let rotation = if flags & B_ROTATION != 0 {
            get_quat(body, &mut pos).ok_or_else(|| corrupt("rotation"))?
        } else {
            Rotation::IDENTITY
        };
        bodies.push(ArchivedBody {
            handle: RigidBodyHandle::from_raw_parts(
                u32::try_from(idx).map_err(|_| corrupt("body_idx_delta"))?,
                generation,
            ),
            body_type,
            mass,
            principal_inertia,
            gravity_scale,
            linear_damping,
            angular_damping,
            local_com,
            frame,
            position,
            velocity,
            angular_velocity,
            rotation,
            // Filled in below from the v7 class section, if this archive has one.
            class: None,
        });
    }

    let nbody_count = usize::try_from(take!("nbody_count")).map_err(|_| corrupt("nbody_count"))?;
    let mut n_body = Vec::with_capacity(nbody_count.min(1 << 16));
    for _ in 0..nbody_count {
        let idx = u32::try_from(take!("nbody_idx")).map_err(|_| corrupt("nbody_idx"))?;
        let generation =
            u32::try_from(take!("nbody_generation")).map_err(|_| corrupt("nbody_generation"))?;
        let gm = takef!("nbody_gm");
        let point_count = usize::try_from(take!("nbody_point_count"))
            .map_err(|_| corrupt("nbody_point_count"))?;
        let mut points = Vec::with_capacity(point_count.min(1 << 16));
        for _ in 0..point_count {
            let offset = takev3!("nbody_point_offset");
            let point_gm = takef!("nbody_point_gm");
            points.push((offset, point_gm));
        }
        let bounding_radius = takef!("nbody_bounding_radius");
        let near_field_factor = takef!("nbody_near_field_factor");
        n_body.push(ArchivedNBody {
            handle: RigidBodyHandle::from_raw_parts(idx, generation),
            gm,
            points,
            bounding_radius,
            near_field_factor,
        });
    }

    let celestial_count =
        usize::try_from(take!("celestial_count")).map_err(|_| corrupt("celestial_count"))?;
    let mut celestials = Vec::with_capacity(celestial_count.min(1 << 12));
    for _ in 0..celestial_count {
        let body_id = *body.get(pos).ok_or_else(|| corrupt("celestial_body_id"))?;
        pos += 1;
        // Non-solar-system body: `CELESTIAL_ID_UNKNOWN` followed by kind + name (see the encoding side).
        // A solar-system body reads not one byte more - which is exactly why v4 archives are still readable.
        let (body_kind, body_name) = if body_id == CELESTIAL_ID_UNKNOWN {
            let kind_code = *body
                .get(pos)
                .ok_or_else(|| corrupt("celestial_body_kind"))?;
            pos += 1;
            let kind = CelestialBodyKind::from_code(kind_code)
                .ok_or_else(|| corrupt("celestial_body_kind"))?;
            (
                Some(kind),
                Some(get_str(body, &mut pos).ok_or_else(|| corrupt("celestial_body_name"))?),
            )
        } else {
            (None, None)
        };
        let position = takev3!("celestial_position");
        let frame_raw = take!("celestial_frame");
        let frame = if frame_raw == 0 {
            None
        } else {
            Some(FrameId::from_index(
                u32::try_from(frame_raw - 1).map_err(|_| corrupt("celestial_frame"))?,
            ))
        };
        let max_sh_degree = u32::try_from(take!("celestial_max_sh_degree"))
            .map_err(|_| corrupt("celestial_max_sh_degree"))?;
        let enabled = match body.get(pos) {
            Some(0) => false,
            Some(1) => true,
            _ => return Err(corrupt("celestial_enabled")),
        };
        pos += 1;
        let j_zonal_n = *body
            .get(pos)
            .ok_or_else(|| corrupt("celestial_j_zonal_n"))?;
        pos += 1;
        if j_zonal_n as usize > crate::gravity::MAX_ZONAL {
            return Err(corrupt("celestial_j_zonal_n"));
        }
        let mut j_zonal = [0.0f64; crate::gravity::MAX_ZONAL];
        for z in j_zonal.iter_mut() {
            *z = takef!("celestial_j_zonal");
        }
        celestials.push(ArchivedCelestial {
            body_id,
            body_kind,
            body_name,
            position,
            frame,
            max_sh_degree,
            enabled,
            j_zonal,
            j_zonal_n,
        });
    }

    let domain_count =
        usize::try_from(take!("domain_count")).map_err(|_| corrupt("domain_count"))?;
    let mut domains = Vec::with_capacity(domain_count.min(4096));
    for _ in 0..domain_count {
        let frame_raw = take!("domain_frame");
        let loaded = match body.get(pos) {
            Some(0) => false,
            Some(1) => true,
            _ => return Err(corrupt("domain_loaded")),
        };
        pos += 1;
        domains.push(ArchivedDomainSlot {
            frame: FrameId::from_index(
                u32::try_from(frame_raw).map_err(|_| corrupt("domain_frame"))?,
            ),
            loaded,
        });
    }

    // --- physical environment config (v4+) ---
    // Read by **version number** only, never by "are there bytes left": v5 adds sections around here, and guessing by length would guess wrong.
    let (sun_position, central_body, adaptive_substeps, adaptive_tolerance, relativistic) =
        if version >= 4 {
            let sun = takev3!("sun_position");
            let central = if version >= 6 {
                // v6: full identity (see `put_central_body`).
                match take!("central_body_present") {
                    0 => None,
                    1 => {
                        let body_id = *body.get(pos).ok_or_else(|| corrupt("central_body"))?;
                        pos += 1;
                        if body_id == CELESTIAL_ID_UNKNOWN {
                            let kind_code =
                                *body.get(pos).ok_or_else(|| corrupt("central_body_kind"))?;
                            pos += 1;
                            let kind = CelestialBodyKind::from_code(kind_code)
                                .ok_or_else(|| corrupt("central_body_kind"))?;
                            let name = get_str(body, &mut pos)
                                .ok_or_else(|| corrupt("central_body_name"))?;
                            Some(CelestialIdentity::Named(kind, name))
                        } else {
                            Some(CelestialIdentity::Solar(body_id))
                        }
                    }
                    _ => return Err(corrupt("central_body_present")),
                }
            } else {
                // v4/v5: bare solar-system id (`0` = none, otherwise `id + 1`).
                match take!("central_body") {
                    0 => None,
                    n => Some(CelestialIdentity::Solar(
                        u8::try_from(n - 1).map_err(|_| corrupt("central_body"))?,
                    )),
                }
            };
            let adaptive = match body.get(pos) {
                Some(0) => false,
                Some(1) => true,
                _ => return Err(corrupt("adaptive_substeps")),
            };
            pos += 1;
            let tol = takef!("adaptive_tolerance");
            let rel = *body.get(pos).ok_or_else(|| corrupt("relativistic"))?;
            pos += 1;
            (sun, central, adaptive, tol, rel)
        } else {
            (Vector::ZERO, None, false, 1e-9, 0u8)
        };

    // --- shared arena capacity (v2+) ---
    // A v1 archive has no such section, so pos equals body.len() exactly here; the version check is used rather than
    // "are there bytes left", because a future v3 would add another section after this - guessing by length would guess wrong.
    let arena = if version >= 2 {
        match body.get(pos) {
            Some(0) => {
                pos += 1;
                None
            }
            Some(1) => {
                pos += 1;
                let bodies = u32::try_from(take!("arena_max_bodies"))
                    .map_err(|_| corrupt("arena_max_bodies"))?;
                let commands = u32::try_from(take!("arena_max_commands"))
                    .map_err(|_| corrupt("arena_max_commands"))?;
                Some((bodies, commands))
            }
            _ => return Err(corrupt("arena flag")),
        }
    } else {
        None
    };

    // --- declared body classes (v7+) ---
    //
    // Read purely by version number, exactly like the arena section above: "are there bytes left"
    // is not evidence of anything once a later version appends another section. The flag byte also
    // keeps "the writer had no classes to record" apart from "this decode cannot say".
    let mut body_class_lost = version < 7;
    if version >= 7 {
        let flag = *body.get(pos).ok_or_else(|| corrupt("cls_section"))?;
        pos += 1;
        match flag {
            0 => body_class_lost = true,
            BODY_CLASS_SECTION_PRESENT => {
                let count =
                    usize::try_from(take!("cls_count")).map_err(|_| corrupt("cls_count"))?;
                let mut cls_idx = 0u64;
                for _ in 0..count {
                    cls_idx = cls_idx
                        .checked_add(take!("cls_idx_delta"))
                        .ok_or_else(|| corrupt("cls_idx_delta"))?;
                    let generation = u32::try_from(take!("cls_generation"))
                        .map_err(|_| corrupt("cls_generation"))?;
                    let tag = *body.get(pos).ok_or_else(|| corrupt("cls_tag"))?;
                    pos += 1;
                    // References are written as `index + 1`, so 0 can never name a frame and a
                    // truncated entry fails here instead of silently binding to frame 0.
                    let frame_ref = |raw: u64| -> Result<FrameId> {
                        if raw == 0 {
                            return Err(corrupt("cls_frame"));
                        }
                        Ok(FrameId::from_index(
                            u32::try_from(raw - 1).map_err(|_| corrupt("cls_frame"))?,
                        ))
                    };
                    let class = match tag {
                        0 => crate::body_role::BodyClass::Star {
                            system: frame_ref(take!("cls_frame"))?,
                        },
                        1 => crate::body_role::BodyClass::Planet {
                            system: frame_ref(take!("cls_frame"))?,
                            class: crate::star_system::PlanetClass::Barycenter,
                        },
                        2 => {
                            let system = frame_ref(take!("cls_frame"))?;
                            let star = usize::try_from(take!("cls_star"))
                                .map_err(|_| corrupt("cls_star"))?;
                            crate::body_role::BodyClass::Planet {
                                system,
                                class: crate::star_system::PlanetClass::SingleStar { star },
                            }
                        }
                        3 => crate::body_role::BodyClass::Satellite {
                            primary: frame_ref(take!("cls_frame"))?,
                        },
                        4 => crate::body_role::BodyClass::Comet {
                            system: frame_ref(take!("cls_frame"))?,
                        },
                        5 => crate::body_role::BodyClass::Asteroid {
                            system: frame_ref(take!("cls_frame"))?,
                        },
                        _ => return Err(corrupt("cls_tag")),
                    };
                    let handle = RigidBodyHandle::from_raw_parts(
                        u32::try_from(cls_idx).map_err(|_| corrupt("cls_idx_delta"))?,
                        generation,
                    );
                    let slot = bodies
                        .iter_mut()
                        .find(|b| b.handle == handle)
                        .ok_or_else(|| corrupt("class entry refers to an unknown body"))?;
                    slot.class = Some(class);
                }
            }
            _ => return Err(corrupt("cls_section")),
        }
    }

    // --- environment configuration (v8+) ---
    //
    // Read purely by version number, like the arena and class sections above. A v7 (or older)
    // archive simply ends after the class section, so every field below keeps the value a world
    // that configured nothing has - and `environment_config_lost` says that it was the file, not
    // the host, that had no answer. Anything present is validated here rather than dropped on
    // restore: a setting that loads and then silently does nothing is exactly the failure this
    // section removes.
    let mut environment_config_lost = version < 8;
    let mut perturbations = Vec::new();
    let mut space_weather = None;
    let mut atmosphere_model = None;
    if version >= 8 {
        let flag = *body.get(pos).ok_or_else(|| corrupt("env_section"))?;
        pos += 1;
        match flag {
            0 => environment_config_lost = true,
            ENVIRONMENT_SECTION_PRESENT => {
                let count = usize::try_from(take!("perturbation_count"))
                    .map_err(|_| corrupt("perturbation_count"))?;
                let mut cfg_idx = 0u64;
                for _ in 0..count {
                    cfg_idx = cfg_idx
                        .checked_add(take!("perturbation_idx_delta"))
                        .ok_or_else(|| corrupt("perturbation_idx_delta"))?;
                    let generation = u32::try_from(take!("perturbation_generation"))
                        .map_err(|_| corrupt("perturbation_generation"))?;
                    let config = get_perturbation(body, &mut pos)
                        .ok_or_else(|| corrupt("perturbation_record"))?;
                    let handle = RigidBodyHandle::from_raw_parts(
                        u32::try_from(cfg_idx).map_err(|_| corrupt("perturbation_idx_delta"))?,
                        generation,
                    );
                    // The configuration belongs to a body of **this** archive. A record for a body
                    // that is not here would be refused by `set_perturbation` on restore - a
                    // dropped setting with no error, which is what this section exists to prevent.
                    if !bodies.iter().any(|b| b.handle == handle) {
                        return Err(corrupt("perturbation entry refers to an unknown body"));
                    }
                    perturbations.push(ArchivedPerturbation { handle, config });
                }
                match body.get(pos) {
                    Some(0) => pos += 1,
                    Some(1) => {
                        pos += 1;
                        let f107 = takef!("space_weather_f107");
                        let f107_ref = takef!("space_weather_f107_ref");
                        let alpha = takef!("space_weather_alpha");
                        let weather = SpaceWeather {
                            f107,
                            f107_ref,
                            alpha,
                        };
                        // The same rule the encoder applied, so a decode can never hand the world a
                        // setting `set_space_weather` would have refused.
                        if !space_weather_representable(&weather) {
                            return Err(corrupt(
                                "space_weather is not a setting the world accepts",
                            ));
                        }
                        space_weather = Some(weather);
                    }
                    _ => return Err(corrupt("space_weather flag")),
                }
                match body.get(pos) {
                    Some(0) => pos += 1,
                    Some(1) => {
                        pos += 1;
                        let code = *body.get(pos).ok_or_else(|| corrupt("atmosphere_model"))?;
                        pos += 1;
                        atmosphere_model = Some(
                            atmosphere_from_code(code)
                                .ok_or_else(|| corrupt("atmosphere_model code"))?,
                        );
                    }
                    _ => return Err(corrupt("atmosphere_model flag")),
                }
            }
            _ => return Err(corrupt("env_section")),
        }
    }

    // --- flight controllers (v9+) ---
    //
    // Read purely by version number, like every section above. A v8 (or older) archive simply ends
    // after the environment section, so the table stays empty and `flight_controllers_lost` says
    // that it was the file, not the world, that had no answer. Every record is validated here (a
    // domain-valid `FlightConfig`, a handle that exists in this archive's body table) instead of
    // being dropped on restore: `flight_controller_create` would refuse an invalid one, and a
    // setting that loads and then silently does nothing is the failure this section removes.
    let mut flight_controllers_lost = version < 9;
    let mut flight_controllers = Vec::new();
    if version >= 9 {
        let flag = *body.get(pos).ok_or_else(|| corrupt("flight_section"))?;
        pos += 1;
        match flag {
            0 => flight_controllers_lost = true,
            FLIGHT_SECTION_PRESENT => {
                let count =
                    usize::try_from(take!("flight_count")).map_err(|_| corrupt("flight_count"))?;
                let mut ctrl_idx = 0u64;
                for _ in 0..count {
                    ctrl_idx = ctrl_idx
                        .checked_add(take!("flight_idx_delta"))
                        .ok_or_else(|| corrupt("flight_idx_delta"))?;
                    let generation = u32::try_from(take!("flight_generation"))
                        .map_err(|_| corrupt("flight_generation"))?;
                    let config = get_flight_config(body, &mut pos)
                        .ok_or_else(|| corrupt("flight_config_record"))?;
                    let handle = RigidBodyHandle::from_raw_parts(
                        u32::try_from(ctrl_idx).map_err(|_| corrupt("flight_idx_delta"))?,
                        generation,
                    );
                    if !bodies.iter().any(|b| b.handle == handle) {
                        return Err(corrupt("flight controller refers to an unknown body"));
                    }
                    flight_controllers.push(ArchivedFlightController { handle, config });
                }
            }
            _ => return Err(corrupt("flight_section")),
        }
    }

    // --- radio sub-world (v9+) ---
    //
    // The enabled flag is a byte of its own, so a radio-disabled v9 archive still says "disabled"
    // instead of looking like a file that could not say. A dropped `Some` would silently stop every
    // antenna and reflector, so anything present is validated (finite scalars, a finite and positive
    // wave speed, reflectors that name a body of this archive) rather than dropped.
    let mut radio_config_lost = version < 9;
    let mut radio = None;
    if version >= 9 {
        let flag = *body.get(pos).ok_or_else(|| corrupt("radio_section"))?;
        pos += 1;
        match flag {
            0 => radio_config_lost = true,
            RADIO_SECTION_PRESENT => match body.get(pos) {
                Some(0) => pos += 1,
                Some(1) => {
                    pos += 1;
                    let wave_speed = takef!("radio_wave_speed");
                    // The same rule the encoder applied: a non-positive speed would silently become
                    // the default in `set_wave_speed`, i.e. a different propagation speed.
                    if wave_speed <= 0.0 {
                        return Err(corrupt("radio_wave_speed is not positive"));
                    }
                    let node_count = usize::try_from(take!("radio_node_count"))
                        .map_err(|_| corrupt("radio_node_count"))?;
                    let mut nodes = Vec::with_capacity(node_count.min(1 << 16));
                    for _ in 0..node_count {
                        // `owner_body` is deliberately **not** checked against the body table: it
                        // is a routing hint ("do not let the ship occlude its own antenna"), and the
                        // radio layer already treats an unresolvable one as "no owner" (it falls
                        // back to the sphere containment test). Rejecting it here would make a
                        // perfectly legal world - a node submitted before its ship was removed -
                        // save into a file that can never be loaded.
                        nodes.push(
                            get_radio_node(body, &mut pos)
                                .ok_or_else(|| corrupt("radio_node_record"))?,
                        );
                    }
                    let reflector_count = usize::try_from(take!("radio_reflector_count"))
                        .map_err(|_| corrupt("radio_reflector_count"))?;
                    let mut reflectors = Vec::with_capacity(reflector_count.min(1 << 16));
                    let mut refl_idx = 0u64;
                    for _ in 0..reflector_count {
                        refl_idx = refl_idx
                            .checked_add(take!("radio_reflector_idx_delta"))
                            .ok_or_else(|| corrupt("radio_reflector_idx_delta"))?;
                        let generation = u32::try_from(take!("radio_reflector_generation"))
                            .map_err(|_| corrupt("radio_reflector_generation"))?;
                        let radius = takef!("radio_reflector_radius");
                        let handle = RigidBodyHandle::from_raw_parts(
                            u32::try_from(refl_idx)
                                .map_err(|_| corrupt("radio_reflector_idx_delta"))?,
                            generation,
                        );
                        if !bodies.iter().any(|b| b.handle == handle) {
                            return Err(corrupt("radio reflector refers to an unknown body"));
                        }
                        reflectors.push(ArchivedReflector { handle, radius });
                    }
                    radio = Some(ArchivedRadio {
                        wave_speed,
                        nodes,
                        reflectors,
                    });
                }
                _ => return Err(corrupt("radio enabled flag")),
            },
            _ => return Err(corrupt("radio_section")),
        }
    }

    if pos != body.len() {
        return Err(corrupt("trailing bytes after world archive body"));
    }

    // Since v7: how far each exact anchor is from the f64 origin the world will actually hold.
    //
    // Reported rather than hidden for the same reason `body_class_lost` exists: at 1e21 m one f64
    // step is 262144 m, so a caller restoring the archive has to know how much precision the
    // physics side keeps after the anchor is re-attached.
    let mut anchor_rounding_m = 0.0f64;
    for frame in &frames {
        let Some(anchor) = &frame.anchor else {
            continue;
        };
        let Ok((position, _)) = anchor.to_position() else {
            continue;
        };
        let (ax, ay, az) = position.xyz();
        let (ox, oy, oz) = frame.origin.xyz();
        let (dx, dy, dz) = (ax - ox, ay - oy, az - oz);
        let distance = (dx * dx + dy * dy + dz * dz).sqrt();
        if distance.is_finite() {
            anchor_rounding_m = anchor_rounding_m.max(distance);
        }
    }

    Ok(WorldArchive {
        timestamp,
        dt,
        gravity,
        solver_iterations,
        ccd_substeps,
        n_body_softening_sq,
        integrator,
        verlet_substeps,
        frames,
        bodies,
        n_body,
        celestials,
        domains,
        arena,
        sun_position,
        central_body,
        adaptive_substeps,
        adaptive_tolerance,
        relativistic_correction: relativistic,
        anchor_rounding_m,
        body_class_lost,
        perturbations,
        space_weather,
        atmosphere_model,
        environment_config_lost,
        flight_controllers,
        radio,
        flight_controllers_lost,
        radio_config_lost,
    })
}
/// The **stable ordinal** of RelativisticCorrection (same reason as the integrator: not `as u8,
/// because an enum's discriminant is its declaration order, and inserting a variant in the middle would make old archives read the wrong correction order).
pub fn relativistic_code(r: crate::world::RelativisticCorrection) -> u8 {
    use crate::world::RelativisticCorrection as R;
    match r {
        R::None => 0,
        R::OnePN => 1,
        R::TwoPN => 2,
        R::Full => 3,
    }
}

/// Stable ordinal -> RelativisticCorrection. Unknown returns None (no guessing a default).
pub fn relativistic_from_code(code: u8) -> Option<crate::world::RelativisticCorrection> {
    use crate::world::RelativisticCorrection as R;
    Some(match code {
        0 => R::None,
        1 => R::OnePN,
        2 => R::TwoPN,
        3 => R::Full,
        _ => return None,
    })
}
