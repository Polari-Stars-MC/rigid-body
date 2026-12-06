//! `shared_arena::layout` submodule — the command-ring wire format.
//!
//! Split out of the original 1028-line `shared_arena.rs` per OPTIMIZATION.md
//! §N5.  The `SharedPhysicsArena` struct itself lives in [`super`] so every
//! sibling impl-block file can construct / destructure it directly.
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

/// Commands the shared command ring understands (protocol v3).
///
/// The same numbering and the same argument layout are used by `mps-cosmos`'s
/// arena; `mps-test`'s parity guard fails when the two drift apart.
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
