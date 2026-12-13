//! `mps_arena::layout` — the command-ring wire format and the per-arena parameters.
//!
//! # Command protocol v3
//!
//! A command slot is 64 bytes:
//!
//! ```text
//! offset  size  field
//!  0      4     cmd_type   (u32, see [`CommandType`])
//!  4      4     body_index (u32, arena index, not a handle)
//!  8      8     a0 (f64)
//! 16      8     a1 (f64)
//! 24      8     a2 (f64)
//! 32      8     a3 (f64)
//! 40      8     a4 (f64)
//! 48      8     a5 (f64)
//! 56      8     a6 (f64)
//! ```
//!
//! The first 32 bytes are byte-identical to protocol v2, so a host that reads
//! `cmd_slot_stride` from the arena header keeps working unchanged for the
//! three-argument commands.  v3 appended `a3..a6` so that the commands whose
//! natural arity is larger than one vector fit: `SetPose` (position + unit
//! quaternion), `SetRotation` (unit quaternion) and the two point commands
//! (`force`/`impulse` + world-space application point).
//!
//! Command numbering, argument meaning and the rejection rules are documented
//! on each [`CommandType`] variant.  Anything that cannot be applied is
//! rejected with an error code: nothing is silently approximated, and nothing
//! is silently dropped.
//!
//! # Two payloads, one protocol
//!
//! The arena protocol is shared by every crate that publishes a shared-memory
//! arena, but the *layout numbers* are not: `mps-core` publishes a 144-byte body
//! slot, `mps-cosmos` a 256-byte one, each crate writes its own magic and layout
//! version into the header, and each one keeps its own capacity caps.  Those
//! differences are not hard-coded here — [`ArenaSpec`] carries them, so the same
//! machinery serves both arenas and a host that speaks the command protocol can
//! drive either one.

/// One drained command from the shared command ring.
///
/// `args` is always [`CMD_ARG_COUNT`] long; the number of arguments a given
/// [`CommandType`] actually consumes is documented on the variant.  Unused
/// entries are whatever the host wrote and must be ignored.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Command {
    /// Raw `cmd_type` field; keep it raw so an unknown command can be reported
    /// instead of being silently discarded by a `match` that has no arm.
    pub cmd_type: u32,
    /// Arena index of the target body.
    pub body_index: u32,
    /// `a0..a6` in wire order.
    pub args: [f64; CMD_ARG_COUNT],
}

impl Command {
    /// `a0..a2` as a vector.
    pub fn vec_at(&self, offset: usize) -> [f64; 3] {
        [
            self.args[offset],
            self.args[offset + 1],
            self.args[offset + 2],
        ]
    }

    /// `a3..a6` as `(x, y, z, w)`, the order every quaternion in this ABI uses.
    pub fn quat_at(&self, offset: usize) -> [f64; 4] {
        [
            self.args[offset],
            self.args[offset + 1],
            self.args[offset + 2],
            self.args[offset + 3],
        ]
    }

    /// The decoded command type, or `None` for a number this build does not
    /// know (also `None` for `AddForceAtPoint`-style holes in the range).
    pub fn kind(&self) -> Option<CommandType> {
        CommandType::from_wire(self.cmd_type)
    }
}

/// Number of `f64` arguments carried by one command slot.
pub const CMD_ARG_COUNT: usize = 7;

/// Byte offset of the `cmd_type` field inside a command slot.
pub const CMD_OFF_TYPE: usize = 0;
/// Byte offset of the `body_index` field inside a command slot.
pub const CMD_OFF_BODY: usize = 4;
/// Byte offset of `a0`, the first `f64` argument, inside a command slot.
pub const CMD_OFF_ARG0: usize = 8;
/// Distance between two consecutive `f64` arguments inside a command slot.
pub const CMD_ARG_STRIDE: usize = 8;

const _: () = {
    // A command slot has to be wide enough for the header words plus every
    // argument: `CMD_ARG_COUNT` and the offsets above are one wire format, so a
    // change to either has to be a change to the slot stride in the spec too.
    assert!(CMD_OFF_ARG0 + CMD_ARG_COUNT * CMD_ARG_STRIDE == 64);
};

/// Commands the shared command ring understands (protocol v3).
///
/// The same numbering and the same argument layout are used by every arena that
/// implements this protocol (`mps-core`, `mps-cosmos`, and any later accessor);
/// `mps-test`'s parity guard fails when two implementations drift apart.
///
/// Every command takes the target body as `body_index` (an arena index) and
/// wakes the body on apply.  A command whose `body_index` is out of range, or
/// whose arguments are non-finite, is rejected with `ERR_NOT_FOUND` /
/// `ERR_INVALID_ARGUMENT` and counted; it is never approximated.
#[repr(u32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CommandType {
    /// `a0..a2` = force (N) applied at the centre of mass.
    AddForce = 0,
    /// `a0..a2` = torque (N·m).
    AddTorque = 1,
    /// `a0..a2` = linear velocity (m/s).
    SetVelocity = 2,
    /// `a0..a2` = position, `a3..a6` = rotation as a unit quaternion
    /// `(x, y, z, w)`.
    ///
    /// An all-zero quaternion is the v2-compatible sentinel for "keep the
    /// current rotation"; any other value must be unit-length within
    /// [`QUAT_NORM_TOLERANCE`] or the command is rejected.
    SetPose = 3,
    /// `a0..a2` = impulse (N·s) applied at the centre of mass.
    ApplyImpulse = 4,
    /// `a0..a2` = angular impulse (N·m·s).
    ApplyTorqueImpulse = 5,
    /// Wake the body.  No arguments.
    WakeUp = 6,
    /// Put the body to sleep.  No arguments.
    Sleep = 7,
    /// `a0..a3` = rotation as a unit quaternion `(x, y, z, w)`.
    ///
    /// Protocol v2 read these three arguments as an axis-angle vector; that
    /// form now has its own number ([`CommandType::SetRotationAxisAngle`]), so a
    /// host still writing axis-angle here is rejected instead of being
    /// reinterpreted.
    SetRotation = 8,
    /// `a0` = gravity scale.  Finite; negative values (inverted gravity) are
    /// allowed.
    SetGravityScale = 9,
    /// `a0` = linear damping.  Must be finite and non-negative.
    SetLinearDamping = 10,
    /// `a0` = angular damping.  Must be finite and non-negative.
    SetAngularDamping = 11,
    /// `a0..a2` = force (N), `a3..a5` = application point in world
    /// coordinates.  The torque about the centre of mass is derived by the
    /// engine, exactly like `rigid_body_add_force_at_point`.
    AddForceAtPoint = 12,
    /// `a0..a2` = rotation axis scaled by the angle in radians (magnitude =
    /// angle).  A vector of magnitude ~0 sets the identity rotation; it is not
    /// a no-op.
    SetRotationAxisAngle = 13,
    /// `a0..a2` = angular velocity (rad/s).
    SetAngularVelocity = 14,
    /// `a0..a2` = impulse (N·s), `a3..a5` = application point in world
    /// coordinates.
    ApplyImpulseAtPoint = 15,
}

impl CommandType {
    /// Highest command number this build understands.
    pub const MAX: u32 = CommandType::ApplyImpulseAtPoint as u32;

    /// Decode a raw `cmd_type` field.
    pub const fn from_wire(value: u32) -> Option<Self> {
        Some(match value {
            0 => CommandType::AddForce,
            1 => CommandType::AddTorque,
            2 => CommandType::SetVelocity,
            3 => CommandType::SetPose,
            4 => CommandType::ApplyImpulse,
            5 => CommandType::ApplyTorqueImpulse,
            6 => CommandType::WakeUp,
            7 => CommandType::Sleep,
            8 => CommandType::SetRotation,
            9 => CommandType::SetGravityScale,
            10 => CommandType::SetLinearDamping,
            11 => CommandType::SetAngularDamping,
            12 => CommandType::AddForceAtPoint,
            13 => CommandType::SetRotationAxisAngle,
            14 => CommandType::SetAngularVelocity,
            15 => CommandType::ApplyImpulseAtPoint,
            _ => return None,
        })
    }

    /// Number of `f64` arguments this command consumes.
    pub const fn arg_count(self) -> usize {
        match self {
            CommandType::WakeUp | CommandType::Sleep => 0,
            CommandType::SetGravityScale
            | CommandType::SetLinearDamping
            | CommandType::SetAngularDamping => 1,
            CommandType::SetRotation => 4,
            CommandType::SetPose => 7,
            CommandType::AddForceAtPoint | CommandType::ApplyImpulseAtPoint => 6,
            _ => 3,
        }
    }
}

/// Tolerance on `|‖q‖ − 1|` for a quaternion received over the command ring.
///
/// The ring is untrusted cross-process input, so a quaternion that is not
/// already unit-length is rejected instead of being normalised: normalising
/// would silently accept an axis-angle vector (the protocol-v2 meaning of
/// `SetRotation`) and turn it into a completely different orientation.
pub const QUAT_NORM_TOLERANCE: f64 = 1e-3;

// ---------------------------------------------------------------------------
// Per-arena parameters
// ---------------------------------------------------------------------------

/// The wire-format parameters one arena crate supplies.
///
/// Everything the machinery in this crate needs to describe *a particular
/// arena's* layout lives here, so the same code drives an arena whose stops are
/// 144-byte body slots carrying a pose, both velocities, a rotation and a change
/// flag (a rigid-body physics world) and one whose slots carry a 256-byte
/// coordinate index (a space simulator) without either crate hard-coding the
/// other's numbers.
///
/// The values are the ones the arena crate already publishes to its own C
/// header: the magic and version words identify which arena a host mapped, the
/// strides and capacities size it, and `segment_bytes` / `max_segments` /
/// `max_total_bytes` bound what may be allocated.
///
/// # Required and optional regions
///
/// Three regions are **required**: the header, the body slots and the command
/// ring. Every other region — collider slots, the event ring, the force report,
/// the integration-parameters block, the force-summary block, the joint region
/// and the body cold region — is **optional**, and "not there" is expressed the
/// way this struct already describes a stride: as zero.
///
/// A region whose capacity is 0 (and, for a slot array, whose stride is 0)
/// occupies **no bytes at all** and publishes **offset 0** in the header, which
/// is what a host reads as "this arena does not have that region". No stride of
/// an absent region is ever used as a divisor: the layout skips the region
/// instead of laying out empty slots for it, so an arena that has no colliders
/// does not have to publish a fake stride to be legal.
///
/// The two fixed regions a payload may or may not publish (force report,
/// integration parameters, force summary) belong to the rigid-body force-law
/// diagnostics, so they follow [`ArenaSpec::has_force_regions`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ArenaSpec {
    /// Header magic identifying this arena flavour ("MPS_AREN", "COSMAREN", ...).
    pub magic: u64,
    /// Layout version written into the header; bump on any layout change.
    pub version: u32,
    /// Size of the header record in bytes (the first payload byte follows it).
    pub header_size: u32,
    /// Stride of one body slot in bytes.
    pub body_slot_stride: u32,
    /// Stride of one collider slot in bytes (0 when the arena has no collider
    /// slots at all: no bytes are reserved and the header publishes offset 0).
    pub collider_slot_stride: u32,
    /// Stride of one command slot in bytes (required: always positive).
    pub cmd_slot_stride: u32,
    /// Stride of one event slot in bytes (0 when the arena has no event ring: no
    /// bytes are reserved and the header publishes offset 0).
    pub event_slot_stride: u32,
    /// Number of joint records the arena reserves (0 when it has no joint
    /// region: no bytes are reserved and the header publishes offset 0).
    ///
    /// Unlike the body, collider, event and command capacities, the joint
    /// capacity is **not** a per-arena creation parameter: the C entry point's
    /// parameter list is frozen, so the flavour carries it here and every arena
    /// of that flavour reserves exactly this many joint records.
    pub max_joints: u32,
    /// Stride of one joint record in bytes (0 when the arena has no joint
    /// region).
    pub joint_slot_stride: u32,
    /// Stride of one body cold record in bytes (0 when the arena has no body
    /// cold region: no bytes are reserved and the header publishes offset 0).
    ///
    /// The cold region holds one record per **body slot** — its capacity is the
    /// body capacity, not a separate word — and carries the per-body fields a
    /// per-frame loop almost never reads (mass, damping, gravity scale, locked
    /// axes, the enable/CCD flags). Keeping them out of the hot slot is what lets
    /// a per-frame read touch one 144-byte slot per body instead of two.
    pub body_cold_slot_stride: u32,
    /// Largest accepted body capacity.
    pub max_bodies: u32,
    /// Largest accepted collider capacity (0 when this arena flavour has no
    /// collider slots, see [`ArenaSpec::collider_side`]).
    pub max_colliders: u32,
    /// Whether this arena flavour publishes a **collider side** at all: collider
    /// slots and the three force-law diagnostics regions written by the
    /// collider/force flush loops.
    ///
    /// This is a flavour property, stated explicitly rather than derived from
    /// `max_colliders != 0 && collider_slot_stride != 0`. The derivation was
    /// implicit, and it conflated two different questions: "may a caller create
    /// this arena with colliders?" (a capacity) and "does this flavour have a
    /// collider side at all?" (a payload property). `mps-core` sets this to
    /// `true` and `mps-cosmos` to `false`; an arena whose flavour has the side
    /// but whose *creation call* asked for zero colliders still reserves the
    /// force-law regions, exactly as it did before.
    pub collider_side: bool,
    /// Largest accepted event capacity (0 when this arena has no event ring).
    pub max_events: u32,
    /// Largest accepted command capacity.
    pub max_commands: u32,
    /// Fixed logical block size of one physical segment.
    pub segment_bytes: u32,
    /// Hard cap on how many segments an arena may be split into.
    pub max_segments: u32,
    /// Hard cap on the total allocation, summed over every segment.
    pub max_total_bytes: usize,
    /// Header `flags` bit meaning "more than one mapping; use the segment
    /// accessors".
    pub flag_segmented: u32,
}

impl ArenaSpec {
    /// Whether this arena publishes the rigid-body force-law diagnostics: the
    /// force-report, integration-parameters and force-summary regions.
    ///
    /// Those three fixed regions are written by the collider/force flush loops,
    /// so they belong to the payload of a flavour that has a collider side at
    /// all. The answer is the explicit [`ArenaSpec::collider_side`] field — not
    /// a derivation from `max_colliders` and `collider_slot_stride`, which
    /// answered "does this *call* create colliders?" and left the actual rule
    /// implicit. `mps-core` sets the field to `true`, `mps-cosmos` to `false`;
    /// neither's reserved regions move because of this, and an arena whose
    /// flavour has the side but whose creation call asked for zero colliders
    /// still reserves the three regions.
    pub const fn has_force_regions(&self) -> bool {
        self.collider_side
    }

    /// Whether the published header is wide enough to carry the frame counter
    /// (`frame_generation`), the joint-region words and the published body-slot
    /// base (`body_slots_offset`).
    ///
    /// This is a property of the *header width*, not of a capacity: the words at
    /// [`crate::header::OFF_FRAME_GENERATION`] and above do not exist in an
    /// arena whose `header_size` stops at
    /// [`crate::header::REGION_HEADER_BYTES`]. A flavour that publishes the
    /// smaller header therefore gets neither the frame counter, the joint region
    /// nor a published body-slot base: its host keeps the legacy rule (the body
    /// slots start right after the header), and nothing may write past its header
    /// record.
    pub const fn has_frame_generation(&self) -> bool {
        self.header_size as usize >= crate::header::FRAME_HEADER_BYTES
    }

    /// Whether the arena reserves a joint region at all.
    ///
    /// A capacity of 0 (or a zero joint slot stride) means it has none: the
    /// region occupies no bytes and the header publishes offset 0 for it, the
    /// same way a zero body capacity describes an arena with no body slots. The
    /// region also needs the frame-bearing header, because the words that
    /// describe it (`joint_slots`, `joint_slot_stride`, `joint_count`) live
    /// there.
    pub const fn has_joints(&self) -> bool {
        self.max_joints != 0 && self.joint_slot_stride != 0 && self.has_frame_generation()
    }

    /// Whether the arena reserves a body cold region at all.
    ///
    /// A zero stride means it has none: the region occupies no bytes and the
    /// header publishes offset 0 for it, exactly like a zero body capacity
    /// describes an arena with no body slots. The region also needs the
    /// frame-bearing header, because the words that describe it
    /// (`body_cold_slots`, `body_cold_slot_stride`) live there.
    ///
    /// Unlike the joint region it carries no capacity word of its own: one cold
    /// record belongs to one body slot, so the region is `max_bodies` records
    /// long and a zero body capacity already switches it off.
    pub const fn has_body_cold(&self) -> bool {
        self.body_cold_slot_stride != 0 && self.has_frame_generation()
    }

    /// Whether the three **required** regions can be described at all: a header
    /// of at least one byte, a positive body slot stride and a positive command
    /// slot stride.
    ///
    /// The optional regions may be switched off by a zero capacity, but these
    /// three may not: an arena whose required region has no stride is not a
    /// legal layout, and creating it is refused (`None`) instead of laying out
    /// slots whose stride the segment plan could not cut on.
    pub const fn is_layout_describable(&self) -> bool {
        self.header_size != 0 && self.body_slot_stride != 0 && self.cmd_slot_stride != 0
    }
}
