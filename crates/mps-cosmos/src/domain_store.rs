//! **File archive** for domains (the store): write everything in a domain to disk when it is unloaded, read it back on load.
//!
//!  §7's load/unload only keeps the state in an **in-process** cache. That is not enough once there are many domains:
//! when the host restarts, the process crashes, or thousands of domains exist at once, the cache has to be swapped out. This module is where that
//! swap-out lands - **one whole subtree** under a domain is stored as **one file**.
//!
//! # What "everything in a domain" includes
//!
//! Not just coordinates. The archive is **self-contained** and carries what it holds in the order of "the world as the host sees it":
//!
//! | content | why it has to be stored |
//! | --- | --- |
//! | frame topology (parent frame) | without it only a pile of isolated coordinates remains, with no idea what hangs under what |
//! | level (`FrameLevel`) | "this is a galaxy, that is a star" is semantics and cannot be derived from coordinates |
//! | **name** (galaxy / sector / star name, ...) | the host uses it to recognise a frame id as a real celestial body; the frame graph has no other source |
//! | a sector's lattice metadata | it cannot be recomputed on rebuild (the lattice parameters may have changed), so it has to come back verbatim |
//! | per-frame origin/rotation/omega | authoritative state, restored bit for bit |
//! | Per-body local coordinates / velocity / **angular velocity** + owning frame + body type | Same reason; "which frame it hangs under" is topology too. Since v5 the angular velocity is archived; v4 and older archives have no such section, so a cold restore uses zero and reports it |
//! | **archive instant** (`i64` microseconds) | otherwise reading it back is only a time capsule and cannot return to "now" |
//!
//! Restoration rebuilds missing descendants under an **existing domain anchor** with the matching frame id and lattice index.
//! The anchor's parent and the rigid-body definitions must already exist: this archive stores only subtree topology and body state.
//!
//! # File format (v5)
//!
//! A compact **custom binary** format instead of serde: the structure maps one-to-one onto the world, there is a single schema, and using
//! JSON/MessagePack would only buy size and dependencies. Everything is little-endian with no alignment padding.
//!
//! ```text
//! u32    magic "MPSD"
//! u16    version (7)
//! u8     reserved (0)
//! u64    checksum (FNV-1a 64, covering every byte after the header)
//! varint edge_exp
//! varint domain_frame_id
//! varint timestamp (zigzag i64 microseconds)
//! bigint index.x / index.y / index.z     (1B sign + varint length + magnitude bytes)
//! u8     flags (bit0 = has a domain name)
//! [varint length + UTF-8]                   domain name (optional)
//! varint frame_count
//!   per frame: varint id_delta
//!              varint parent_plus1 (0 = no parent)
//!              varint level_plus1 (0 = undeclared)
//!              u8 flags(bit0 origin / bit1 rotation / bit2 omega /
//!                        bit3 name / bit4 sector / bit5 anchor)
//!              [origin 3×f64] [rotation 4×f64] [omega 3×f64]
//!              [sector: 3×i128 + varint sector_edge_exp]
//!              [name: varint length + UTF-8]
//!              [anchor: varint length + StoredCoord (tag + payload)]   (v6)
//! varint body_count
//!   per body:  varint idx_delta, varint generation, varint frame_id_plus1,
//!              u8 body_type, position 3×f64, velocity 3×f64
//! u8     angvel_section(1 = section present, 0 = absent)
//!   [varint angvel_count
//!     per entry: varint idx_delta, varint generation, angvel 3×f64]
//! u8     cls_section(1 = section present, 0 = absent)                    (v7)
//!   [varint cls_count
//!     per entry: varint idx_delta, varint generation, u8 class_tag,
//!                varint frame_ref_plus1, [varint star_index for an S-type planet]]
//! ```
//!
//! # Version compatibility matrix
//!
//! | Archive | This program | Meaning |
//! | --- | --- | --- |
//! | v7 | read + write | The tail also carries the declared body classes ([`ArchivedBody::class`]) |
//! | v6 | read only | A frame may carry an exact anchor ([`ArchivedFrame::anchor`]); no class section |
//! | v5 | read only | Body angular velocity is archived (optional tail section) |
//! | v4 | read only | No angular-velocity section: restore uses zero and sets `DomainArchive::angular_velocity_lost` |
//!
//! The check is a range (`DOMAIN_ARCHIVE_MIN_VERSION..=DOMAIN_ARCHIVE_VERSION`), not
//! an equality: equality would turn "add one optional section" into "every existing
//! archive becomes unreadable". The reverse is not offered — an archive newer than
//! this program is rejected, because a missing section cannot be reconstructed and
//! guessing a default silently changes the dynamics.
//!
//! Why the minimum is 4 and not 1: this repository has **only ever written v4**
//! domain archives (`git log -S "DOMAIN_ARCHIVE_VERSION"` shows the constant was 4
//! from the day the module landed). No released code produced a v1–v3 file, so
//! inventing a layout for them would convert "unrecognised format" into "silently
//! loads the wrong world".
//!
//! # Where the space saving comes from (and **without losing a single bit**)
//!
//! Coordinates are f64 and have to be **restored bit for bit** (the authoritative state), so quantisation and lossy compression are
//! ruled out - they would make "unload then load" no longer the identity, and that is the only correctness standard an archive has.
//!
//! The saving comes from four places, all lossless:
//!
//! 1. **Field-omission bits**: `origin == ZERO`, identity orientation, `omega == ZERO`, no name and no sector
//!    metadata each take 1 bit and write no bytes. The identity orientation alone is **32 bytes**.
//! 2. **Variable-length integers**: counts, frame-id deltas, parent frame numbers, body-handle deltas and the timestamp are all LEB128. When frame ids are
//!    consecutive each one takes 1 byte (instead of 4).
//! 3. **No alignment padding**: no 8-byte holes.
//! 4. **Names stored at their natural UTF-8 length**: no fixed-width padding (name lengths vary widely, fixed width only wastes space).
//!
//! Almost all of the remaining bytes are the f64s themselves (8 bytes each), which is the lossless lower bound.
//!
//! # Paths
//!
//! Both usages exist: `save`/`load` use a deterministic file name derived by the library, while `save_archive_to` /
//! `load_archive_from` take an **absolute** path from the caller (the C ABI / JNI go this way). Relative paths are
//! always rejected - their resolution base is the process's working directory, external state the host may change at any time.
//!

use crate::domain::DomainIndex;
use crate::frames::{FrameId, FrameLevel};
use crate::offset::{Offset, Position};
use crate::sector::SectorIndex;
use num_bigint::BigInt;
use rapier3d::prelude::{RigidBodyHandle, RigidBodyType, Rotation, Vector};
use std::fs;
use std::io::{Error, ErrorKind, Result};
use std::path::{Path, PathBuf};

/// Archive file magic number (written little-endian as `MPSD`).
pub const DOMAIN_ARCHIVE_MAGIC: u32 = 0x4453_504D;
/// Archive format version. v2 added frame topology / level / name / sector metadata;
/// v4 switched the timestamp to `i64` microseconds; v5 appends an optional
/// **angular-velocity section** after the body records; v6 adds an optional
/// **exact anchor** to a frame record (see [`ArchivedFrame::anchor`]); v7 appends an
/// optional **body-class section** (see [`ArchivedBody::class`]).
pub const DOMAIN_ARCHIVE_VERSION: u16 = 7;
/// Oldest version this decoder still reads.
///
/// Migration policy is the same as [`crate::world_store::WORLD_ARCHIVE_MIN_VERSION`]:
/// **every new section is optional**, so old archives stay readable by a new
/// program, while an old program must reject a newer archive (it cannot invent
/// the missing section).
///
/// The value is `4`, not `1`, because this repository has only ever written v4
/// domain archives (see the version matrix in the module docs). Fabricating a
/// v1–v3 layout would turn "unrecognised format" into "silently loads the wrong
/// world".
pub const DOMAIN_ARCHIVE_MIN_VERSION: u16 = 4;
/// Archive file extension.
pub const DOMAIN_ARCHIVE_EXT: &str = "mpsdom";

// Presence bits for the frame fields.
const FLAG_ORIGIN: u8 = 1 << 0;
const FLAG_ROTATION: u8 = 1 << 1;
const FLAG_OMEGA: u8 = 1 << 2;
const FLAG_NAME: u8 = 1 << 3;
const FLAG_SECTOR: u8 = 1 << 4;
/// Since v6: the frame also carries an exact [`ArchivedFrame::anchor`] after its other fields.
const FLAG_ANCHOR: u8 = 1 << 5;
const FRAME_FLAGS_KNOWN: u8 =
    FLAG_ORIGIN | FLAG_ROTATION | FLAG_OMEGA | FLAG_NAME | FLAG_SECTOR | FLAG_ANCHOR;

// The domain-name bit of the archive header.
const ARCHIVE_HAS_NAME: u8 = 1 << 0;

// Presence byte of the tail angular-velocity section (v5). `1` = section present;
// `0` = absent (restore then uses zero and the report says so).
const ANGVEL_SECTION_PRESENT: u8 = 1;
/// Presence flag of the v7 body-class section (same convention as the angular-velocity one).
const BODY_CLASS_SECTION_PRESENT: u8 = 1;

/// Store-layer error: either a frame-graph error or a file IO error.
///
/// Split in two rather than stuffing io into `FrameError`: `FrameError` is the source of the C ABI error codes,
/// every variant maps to a stable status code, and file IO is not the frame graph's business.
#[derive(Debug)]
pub enum StoreError {
    /// Frame-graph / lifecycle error (the domain does not exist, is not loaded, a frame is missing, the topology does not match, ...).
    Frame(crate::frames::FrameError),
    /// File-system error.
    Io(std::io::Error),
}

impl From<crate::frames::FrameError> for StoreError {
    fn from(e: crate::frames::FrameError) -> Self {
        Self::Frame(e)
    }
}

impl From<std::io::Error> for StoreError {
    fn from(e: std::io::Error) -> Self {
        Self::Io(e)
    }
}

impl std::fmt::Display for StoreError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Frame(e) => write!(f, "frame error: {e:?}"),
            Self::Io(e) => write!(f, "io error: {e}"),
        }
    }
}

impl std::error::Error for StoreError {}

/// **One frame** in the archive: topology + semantics + state - all of it is needed to rebuild.
#[derive(Clone, Debug, PartialEq)]
pub struct ArchivedFrame {
    /// Frame id.
    pub id: FrameId,
    /// Parent frame; `None` = no parent inside this subtree (the domain frame itself, or an orphan root).
    pub parent: Option<FrameId>,
    /// Level; `None` = undeclared.
    pub level: Option<FrameLevel>,
    /// Human-readable name (galaxy / sector / star name, ...).
    pub name: Option<String>,
    /// Origin (parent-frame coordinates).
    pub origin: Offset,
    /// Orientation (relative to the parent).
    pub rotation: Rotation,
    /// Angular velocity (measured in the parent frame).
    pub omega: Vector,
    /// Sector lattice metadata (`i128` index + edge-length exponent).
    pub sector: Option<(SectorIndex, u32)>,
    /// **Exact anchor** for frames whose scale f64 cannot carry (a galaxy origin), since v6.
    ///
    /// The runtime stores `origin` as f64, so at `1e21 m` the grid step is `2.6e5 m`: a galaxy
    /// catalogue value with metre detail is rounded the moment it enters memory. This field is
    /// the **archive's** copy of that value in a form that can hold it
    /// ([`crate::storage::StoredCoord::Galaxy`] is decimal metres at scale 6, and
    /// [`crate::storage::StoredCoord::Sector`] / [`crate::storage::StoredCoord::Domain`] are
    /// unbounded integers). Nothing in the physics path reads it - it exists so a save file
    /// keeps what the caller supplied.
    ///
    /// `None` = the archive records only the f64 origin, which is what every frame did before
    /// v6 and what every frame without an annotated anchor still does.
    pub anchor: Option<crate::storage::StoredCoord>,
}

/// **One body** in the archive: state + which frame it hangs under (part of the topology).
///
/// `angular_velocity` is part of the state since format v5. Older (v4) archives
/// have no such section; reading one yields zero and sets
/// [`DomainArchive::angular_velocity_lost`], so the caller can tell "the body
/// does not spin" from "the archive could not say".
#[derive(Clone, Debug, PartialEq)]
pub struct ArchivedBody {
    /// Rigid-body handle.
    pub handle: RigidBodyHandle,
    /// The frame it belongs to.
    pub frame: FrameId,
    /// In-frame coordinates (the authoritative value).
    pub position: Position,
    /// In-frame velocity (the authoritative value).
    pub velocity: Vector,
    /// Frame-local angular velocity (authoritative). Archived since v5; an older
    /// archive decodes to zero and sets [`DomainArchive::angular_velocity_lost`].
    pub angular_velocity: Vector,
    /// Body type (frozen to `Fixed` while unloaded, restored on load).
    pub body_type: RigidBodyType,
    /// **What this body is**, as the host declared it (since v7; see [`crate::body_role`]).
    ///
    /// `None` = the host never classified it, which is legal and is what every archive before
    /// v7 produces. An archive older than v7 decodes every body as `None` and sets
    /// [`DomainArchive::body_class_lost`].
    pub class: Option<crate::body_role::BodyClass>,
}

/// The complete archive of one domain (the product of [`DomainStore::load`]).
#[derive(Clone, Debug, PartialEq)]
pub struct DomainArchive {
    /// The domain frame.
    pub frame: FrameId,
    /// **Archive instant** (cosmos timestamp, `i64` microseconds, ).
    ///
    /// Stored as an integer: f64 seconds lose digits at large instants, and the timestamp is part of the archive - once it is inaccurate,
    /// "how far behind is this domain" can never be worked out. The gap is computed from it on reload, see
    /// [`CosmosWorld::domain_restore_and_catch_up_from`](crate::world::CosmosWorld::domain_restore_and_catch_up_from).
    ///
    pub timestamp: i64,
    /// Lattice index.
    pub index: DomainIndex,
    /// Edge-length exponent.
    pub edge_exp: u32,
    /// Domain name.
    pub name: Option<String>,
    /// All frames in the domain subtree (ascending id).
    pub frames: Vec<ArchivedFrame>,
    /// All in-frame bodies in the domain subtree.
    pub bodies: Vec<ArchivedBody>,
    /// **Whether this decode lost the body angular velocities** (v4 and older
    /// archives have no such section).
    ///
    /// `true` means the archive carried no angular-velocity information and every
    /// [`ArchivedBody::angular_velocity`] is zero. That is not an error (old
    /// archives stay readable), but the host must be able to tell "these bodies
    /// never spun" from "the archive cannot say how fast they spun": the latter
    /// silently turns a rotating galaxy into a frozen one, and no numeric
    /// assertion would notice. Always `false` when written: the encoder always
    /// emits the section.
    pub angular_velocity_lost: bool,
    /// **How far the runtime f64 origin of an annotated frame is from the exact anchor this
    /// archive carries**, in metres (0 when they agree or when nothing was annotated).
    ///
    /// Since v6 a frame may carry [`ArchivedFrame::anchor`], whose whole purpose is to be more
    /// precise than f64 at galaxy scale. Restoring it into the world necessarily rounds it back
    /// onto the f64 grid, so the honest report is the size of that rounding: the caller can then
    /// say "this frame is only approximate in memory, the archive has the exact value".
    pub anchor_rounding_m: f64,
    /// **Whether this decode lost the declared body classes** (a v6 or older archive has no such
    /// section).
    ///
    /// `true` means every [`ArchivedBody::class`] is `None` because the archive could not say,
    /// not because the host never classified anything. Same reasoning as
    /// [`Self::angular_velocity_lost`]: "unclassified" and "unknown" lead to different decisions.
    pub body_class_lost: bool,
}

/// The result of one "load the archive (+ catch up on time)".
///
/// It lays out "the archive instant" and "the world's now" explicitly instead of leaving the caller to guess: how long a domain was
/// unloaded and how much this load caught up are both quantities the host needs to know.
///
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DomainRestoreReport {
    /// The instant in the archive (`i64` microseconds).
    pub archive_micros: i64,
    /// The world's instant at load time (`i64` microseconds).
    pub world_micros: i64,
    /// The difference between the two (microseconds); `> 0` means the domain is that far "behind".
    ///
    /// An integer difference rather than a float one: subtracting two `i64` microseconds is exact, while f64 seconds at large
    /// instants lose digits - exactly where the "gap" most needs precision.
    pub gap_micros: i64,
    /// `true` only when every attempted catch-up step actually advanced the world.
    ///
    /// This is *not* the same as "the backlog is fully consumed": see `truncated`.
    /// It is also not the same as "some steps ran" — a backlog large enough that the
    /// derived sub-step exceeds the per-step ceiling produces only rejected steps,
    /// and reporting that as caught up would silently stop the host from
    /// compensating (the far worse outcome).
    pub caught_up: bool,
    /// How many steps the catch-up took (`0` = none).
    pub catch_up_steps: u32,
    /// **Whether the step count was clamped by MAX_CATCH_UP_STEPS** (i.e. it did not really catch up).
    ///
    /// caught_up == true only says "steps were run", not "it caught up". A domain 33 days behind needs
    /// 2.8 million steps at a 1 s step, and once clamped to 4096 steps sub_dt becomes several hundred seconds -
    /// that is one **coarse calculation with a large step**, not "caught up". The host uses this to decide whether to keep catching up
    /// (call again) or accept the approximation. Early versions lacked this field, so the two cases could not be told apart.
    pub truncated: bool,
    /// The substep actually used (seconds). `0` = none.
    pub sub_dt: f64,
    /// **This restore lost the body angular velocities** (the archive is v4 or
    /// older, so it has no angular-velocity section).
    ///
    /// When `true`, every body in the domain had its angular velocity explicitly
    /// reset to zero. That is the documented compatibility behaviour for old
    /// archives, but the host has to know: a rotating galaxy comes back frozen,
    /// and the orbit shape looks fine until torque coupling (J2, tides, solar
    /// pressure) starts to bend the trajectory.
    pub angular_velocity_lost: bool,
}

impl DomainRestoreReport {
    /// The gap converted to seconds (f64), for display and physics only - do **not** store it back into a timestamp.
    pub fn gap_seconds(&self) -> f64 {
        crate::world::seconds_from_micros(self.gap_micros)
    }
}

/// Statistics of one write (the byte counts prove the space was really saved).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ArchiveStats {
    /// Bytes written to disk.
    pub bytes: usize,
    /// Bytes a naive layout would take, with every f64 and integer at full fixed width and names padded to 32 bytes.
    pub naive_bytes: usize,
}

impl ArchiveStats {
    /// Fraction saved relative to the naive layout (`0.0..1.0`).
    pub fn saved_ratio(&self) -> f64 {
        if self.naive_bytes == 0 {
            return 0.0;
        }
        1.0 - self.bytes as f64 / self.naive_bytes as f64
    }
}

/// The domain store.
#[derive(Clone, Debug)]
pub struct DomainStore {
    root: PathBuf,
}

impl DomainStore {
    /// Set the root directory (only needed when using the derived file names of `save`/`load`).
    pub fn new(root: impl Into<PathBuf>) -> Self {
        Self { root: root.into() }
    }

    /// Root directory.
    pub fn root(&self) -> &Path {
        &self.root
    }

    /// The path of this domain's archive file (deterministic, derived from the index).
    pub fn archive_path(&self, index: &DomainIndex, edge_exp: u32) -> Result<PathBuf> {
        let name = format!(
            "{}_{}_{}_{}.{}",
            edge_exp, index.x, index.y, index.z, DOMAIN_ARCHIVE_EXT
        );
        // The index is an integer string and normally contains no separator; this blocks it once more so that a future encoding change cannot write files
        // outside the root directory (path traversal is the easiest mistake to make in a store layer).
        if name.contains(['/', '\\']) || name.contains("..") {
            return Err(Error::new(
                ErrorKind::InvalidInput,
                "domain index produced an unsafe archive file name",
            ));
        }
        Ok(self.root.join(name))
    }

    /// Whether this domain already has an archive.
    pub fn exists(&self, index: &DomainIndex, edge_exp: u32) -> bool {
        self.archive_path(index, edge_exp)
            .map(|p| p.is_file())
            .unwrap_or(false)
    }

    /// Validate an **absolute** path.
    ///
    /// Every store entry point requires an absolute path: a relative path is resolved against the **process's working directory**, and that working
    /// directory is external state the host may change at any time. The same domain landing in two different files on two unloads, or being written to a directory
    /// the host never expected, both come from that "implicit base" - so it is rejected outright instead of being guessed
    /// on the caller's behalf. An empty path is rejected too (it degrades to the current directory).
    pub fn ensure_absolute(path: &Path) -> Result<()> {
        if path.as_os_str().is_empty() {
            return Err(Error::new(
                ErrorKind::InvalidInput,
                "storage path is empty; an absolute file path is required",
            ));
        }
        if !path.is_absolute() {
            return Err(Error::new(
                ErrorKind::InvalidInput,
                format!(
                    "storage path must be absolute (got {}); a relative path is resolved \
                     against the process working directory, which is not stable",
                    path.display()
                ),
            ));
        }
        Ok(())
    }

    /// **Write** to an **absolute file path** given by the caller (a missing directory is created).
    pub fn save_archive_to(&self, path: &Path, archive: &DomainArchive) -> Result<ArchiveStats> {
        Self::ensure_absolute(path)?;
        let (bytes, naive) = encode_archive(archive);
        write_atomically(path, &bytes)?;
        Ok(ArchiveStats {
            bytes: bytes.len(),
            naive_bytes: naive,
        })
    }

    /// Read back from an **absolute file path** given by the caller.
    pub fn load_archive_from(&self, path: &Path) -> Result<DomainArchive> {
        Self::ensure_absolute(path)?;
        decode_archive(&fs::read(path)?)
    }

    /// Delete the archive at the given absolute path. Returns whether something was actually deleted.
    pub fn remove_at(&self, path: &Path) -> Result<bool> {
        Self::ensure_absolute(path)?;
        match fs::remove_file(path) {
            Ok(()) => Ok(true),
            Err(e) if e.kind() == ErrorKind::NotFound => Ok(false),
            Err(e) => Err(e),
        }
    }

    /// **Write** a domain's archive with the file name derived from the index ([`Self::archive_path`]).
    pub fn save(&self, archive: &DomainArchive) -> Result<ArchiveStats> {
        let path = self.archive_path(&archive.index, archive.edge_exp)?;
        self.save_archive_to(&path, archive)
    }

    /// **Read** a domain's archive (file name derived from the index). A missing file returns `NotFound`.
    pub fn load(&self, index: &DomainIndex, edge_exp: u32) -> Result<DomainArchive> {
        let path = self.archive_path(index, edge_exp)?;
        self.load_archive_from(&path)
    }

    /// Delete this domain's archive. Returns whether something was actually deleted.
    pub fn remove(&self, index: &DomainIndex, edge_exp: u32) -> Result<bool> {
        let path = self.archive_path(index, edge_exp)?;
        self.remove_at(&path)
    }
}

/// Atomic write: write a `.tmp` file in the same directory first, then `rename`.
///
/// A mid-way failure leaves no half-written archive - half an archive is worse than none, because it looks like a valid **old** state.
pub(crate) fn write_atomically(path: &Path, bytes: &[u8]) -> Result<()> {
    if let Some(dir) = path.parent()
        && !dir.as_os_str().is_empty()
    {
        fs::create_dir_all(dir)?;
    }
    let mut tmp_name = path
        .file_name()
        .map(|n| n.to_os_string())
        .unwrap_or_default();
    tmp_name.push(".tmp");
    let tmp = path.with_file_name(tmp_name);
    fs::write(&tmp, bytes)?;
    // rename is atomic within one directory (both POSIX and Windows' MoveFileEx).
    fs::rename(&tmp, path).inspect_err(|_| {
        let _ = fs::remove_file(&tmp);
    })
}

// ---------------------------------------------------------------------------
// Encoding primitives
// ---------------------------------------------------------------------------

/// zigzag: map a signed `i64` onto unsigned, so that small negatives and small positives each take 1 byte.
pub(crate) fn zigzag_i64(v: i64) -> u64 {
    ((v << 1) ^ (v >> 63)) as u64
}

pub(crate) fn unzigzag_i64(v: u64) -> i64 {
    ((v >> 1) as i64) ^ -((v & 1) as i64)
}

/// LEB128 unsigned variable-length integer.
pub(crate) fn put_varint(out: &mut Vec<u8>, mut v: u64) {
    loop {
        let mut byte = (v & 0x7F) as u8;
        v >>= 7;
        if v != 0 {
            byte |= 0x80;
        }
        out.push(byte);
        if v == 0 {
            break;
        }
    }
}

/// LEB128 decoding; returns `None` on overflow, beyond 64 bits, or truncation.
pub(crate) fn get_varint(input: &[u8], pos: &mut usize) -> Option<u64> {
    let mut result = 0u64;
    let mut shift = 0u32;
    loop {
        let byte = *input.get(*pos)?;
        *pos += 1;
        if shift >= 64 {
            return None;
        }
        result |= ((byte & 0x7F) as u64) << shift;
        if byte & 0x80 == 0 {
            return Some(result);
        }
        shift += 7;
    }
}

pub(crate) fn put_f64(out: &mut Vec<u8>, v: f64) {
    out.extend_from_slice(&v.to_le_bytes());
}

pub(crate) fn get_f64(input: &[u8], pos: &mut usize) -> Option<f64> {
    let end = pos.checked_add(8)?;
    let mut buf = [0u8; 8];
    buf.copy_from_slice(input.get(*pos..end)?);
    *pos = end;
    Some(f64::from_le_bytes(buf))
}

pub(crate) fn put_vec3(out: &mut Vec<u8>, v: Vector) {
    put_f64(out, v.x);
    put_f64(out, v.y);
    put_f64(out, v.z);
}

fn get_vec3(input: &[u8], pos: &mut usize) -> Option<Vector> {
    Some(Vector::new(
        get_f64(input, pos)?,
        get_f64(input, pos)?,
        get_f64(input, pos)?,
    ))
}
/// Quaternions are stored as ijKw (the same order as the JNI/arena slot layout, so two orderings cannot drift apart).
pub(crate) fn put_quat(out: &mut Vec<u8>, q: Rotation) {
    put_f64(out, q.x);
    put_f64(out, q.y);
    put_f64(out, q.z);
    put_f64(out, q.w);
}

pub(crate) fn get_quat(input: &[u8], pos: &mut usize) -> Option<Rotation> {
    let x = get_f64(input, pos)?;
    let y = get_f64(input, pos)?;
    let z = get_f64(input, pos)?;
    let w = get_f64(input, pos)?;
    // A non-finite or zero-norm quaternion cannot represent an orientation. Reject it rather than normalising - normalising would turn a
    // corrupt value into an orientation that "looks valid" and the error would be hidden.
    let q = Rotation::from_xyzw(x as _, y as _, z as _, w as _);
    if !x.is_finite() || !y.is_finite() || !z.is_finite() || !w.is_finite() {
        return None;
    }
    if (x * x + y * y + z * z + w * w).sqrt() < 1e-6 {
        return None;
    }
    Some(q)
}

/// Signed magnitude: `1 byte sign + varint length + magnitude bytes (big-endian)`.
pub(crate) fn put_mag(out: &mut Vec<u8>, negative: bool, mag: &[u8]) {
    out.push(u8::from(negative));
    put_varint(out, mag.len() as u64);
    out.extend_from_slice(mag);
}

pub(crate) fn get_mag(input: &[u8], pos: &mut usize) -> Option<(bool, Vec<u8>)> {
    let negative = *input.get(*pos)? != 0;
    *pos += 1;
    let len = usize::try_from(get_varint(input, pos)?).ok()?;
    let end = pos.checked_add(len)?;
    let mag = input.get(*pos..end)?.to_vec();
    *pos = end;
    Some((negative, mag))
}

pub(crate) fn put_bigint(out: &mut Vec<u8>, v: &BigInt) {
    let (sign, mag) = v.to_bytes_be();
    put_mag(out, sign == num_bigint::Sign::Minus, &mag);
}

pub(crate) fn get_bigint(input: &[u8], pos: &mut usize) -> Option<BigInt> {
    let (negative, mag) = get_mag(input, pos)?;
    let sign = if negative {
        num_bigint::Sign::Minus
    } else if mag.iter().all(|b| *b == 0) {
        num_bigint::Sign::NoSign
    } else {
        num_bigint::Sign::Plus
    };
    Some(BigInt::from_bytes_be(sign, &mag))
}

/// A sector index is an `i128`: variable length is used (a small index takes 2 bytes, a fixed 16 bytes would be far too wasteful).
pub(crate) fn put_i128(out: &mut Vec<u8>, v: i128) {
    let bytes = v.to_be_bytes();
    let negative = v < 0;
    // Strip the leading sign-extension bytes, keeping only the significant magnitude.
    let mut start = 0usize;
    while start < 15 {
        let cur = bytes[start];
        let next = bytes[start + 1];
        let redundant = if negative {
            cur == 0xFF && next & 0x80 != 0
        } else {
            cur == 0x00 && next & 0x80 == 0
        };
        if !redundant {
            break;
        }
        start += 1;
    }
    put_mag(out, negative, &bytes[start..]);
}

pub(crate) fn get_i128(input: &[u8], pos: &mut usize) -> Option<i128> {
    let (negative, mag) = get_mag(input, pos)?;
    if mag.len() > 16 {
        return None;
    }
    // The sign bit of the first magnitude byte must agree with `negative`.
    //
    // Without this check a 16-byte **positive** amplitude whose top bit is 1 lands
    // in the sign bit of `i128::from_be_bytes` and reads back negative — the file
    // says +2^127-1 and the program sees -1 while the checksum still matches (the
    // bytes are intact, the decoder is wrong). The negative side needs the same
    // rule for a different reason: a "negative" magnitude whose first bit is 0 is
    // not a form `put_i128` ever produces, so accepting it means accepting an
    // encoding invented somewhere else.
    if let Some(&first) = mag.first()
        && negative != (first & 0x80 != 0)
    {
        return None;
    }
    let mut buf = if negative { [0xFFu8; 16] } else { [0u8; 16] };
    buf[16 - mag.len()..].copy_from_slice(&mag);
    Some(i128::from_be_bytes(buf))
}

pub(crate) fn put_str(out: &mut Vec<u8>, s: &str) {
    put_varint(out, s.len() as u64);
    out.extend_from_slice(s.as_bytes());
}

pub(crate) fn get_str(input: &[u8], pos: &mut usize) -> Option<String> {
    let len = usize::try_from(get_varint(input, pos)?).ok()?;
    let end = pos.checked_add(len)?;
    let s = std::str::from_utf8(input.get(*pos..end)?).ok()?.to_owned();
    *pos = end;
    Some(s)
}

pub(crate) fn body_type_code(t: RigidBodyType) -> u8 {
    match t {
        RigidBodyType::Dynamic => 0,
        RigidBodyType::Fixed => 1,
        RigidBodyType::KinematicVelocityBased => 2,
        RigidBodyType::KinematicPositionBased => 3,
        RigidBodyType::SoftFrame => 4,
    }
}

pub(crate) fn body_type_from(code: u8) -> Option<RigidBodyType> {
    Some(match code {
        0 => RigidBodyType::Dynamic,
        1 => RigidBodyType::Fixed,
        2 => RigidBodyType::KinematicVelocityBased,
        3 => RigidBodyType::KinematicPositionBased,
        4 => RigidBodyType::SoftFrame,
        _ => return None,
    })
}

/// FNV-1a 64: **corruption detection** only, not a cryptographic check (catches truncation and bit flips, not tampering).
pub(crate) fn fnv1a64(bytes: &[u8]) -> u64 {
    let mut hash = 0xcbf2_9ce4_8422_2325u64;
    for b in bytes {
        hash ^= *b as u64;
        hash = hash.wrapping_mul(0x0000_0100_0000_01B3);
    }
    hash
}

/// Byte count of the naive layout (used to quantify "how much was saved").
fn naive_len(a: &DomainArchive) -> usize {
    // header 15 + edge_exp 4 + domain frame id 4 + timestamp 8 + index 3×16 + domain-name flag 1 + domain name fixed 32
    // + per frame 4(id)+4(parent)+1(level)+1(flags)+80(state)+16(sector)+32(name)
    // + per body 8(handle)+4(frame)+1(body type)+48(state)
    15 + 4
        + 4
        + 8
        + 48
        + 1
        + 32
        + a.frames.len() * (4 + 4 + 1 + 1 + 80 + 16 + 32)
        + 4
        + a.bodies.len() * (8 + 4 + 1 + 48)
}

fn encode_archive(a: &DomainArchive) -> (Vec<u8>, usize) {
    let naive = naive_len(a);
    let mut body = Vec::new();

    put_varint(&mut body, a.edge_exp as u64);
    put_varint(&mut body, a.frame.index() as u64);
    // The timestamp is i64 microseconds: zigzag variable length (a negative value = before the epoch, `0` takes 1 byte).
    put_varint(&mut body, zigzag_i64(a.timestamp));
    put_bigint(&mut body, &a.index.x);
    put_bigint(&mut body, &a.index.y);
    put_bigint(&mut body, &a.index.z);
    match a.name.as_deref().filter(|s| !s.is_empty()) {
        Some(name) => {
            body.push(ARCHIVE_HAS_NAME);
            put_str(&mut body, name);
        }
        None => body.push(0),
    }

    // Frames in ascending id: with consecutive ids every delta is 1 (1 byte), and a parent always appears first (rebuild-friendly).
    let mut frames: Vec<&ArchivedFrame> = a.frames.iter().collect();
    frames.sort_by_key(|f| f.id.index());
    put_varint(&mut body, frames.len() as u64);
    let mut prev_id = 0u64;
    for f in frames {
        let cur = f.id.index() as u64;
        put_varint(&mut body, cur.saturating_sub(prev_id));
        prev_id = cur;
        put_varint(&mut body, f.parent.map_or(0, |p| p.index() as u64 + 1));
        put_varint(&mut body, f.level.map_or(0, |l| l.rank() as u64 + 1));

        let mut flags = 0u8;
        if f.origin != Offset::ZERO {
            flags |= FLAG_ORIGIN;
        }
        // `set_rotation` folds the identity into `None`, and omitting the identity orientation does not change the restored result.
        if f.rotation != Rotation::IDENTITY {
            flags |= FLAG_ROTATION;
        }
        if f.omega != Vector::ZERO {
            flags |= FLAG_OMEGA;
        }
        if f.name.as_deref().is_some_and(|s| !s.is_empty()) {
            flags |= FLAG_NAME;
        }
        if f.sector.is_some() {
            flags |= FLAG_SECTOR;
        }
        if f.anchor.is_some() {
            flags |= FLAG_ANCHOR;
        }
        body.push(flags);
        if flags & FLAG_ORIGIN != 0 {
            put_vec3(&mut body, f.origin.to_vector());
        }
        if flags & FLAG_ROTATION != 0 {
            put_f64(&mut body, f.rotation.x);
            put_f64(&mut body, f.rotation.y);
            put_f64(&mut body, f.rotation.z);
            put_f64(&mut body, f.rotation.w);
        }
        if flags & FLAG_OMEGA != 0 {
            put_vec3(&mut body, f.omega);
        }
        if let Some((idx, edge_exp)) = &f.sector {
            put_i128(&mut body, idx.x);
            put_i128(&mut body, idx.y);
            put_i128(&mut body, idx.z);
            put_varint(&mut body, *edge_exp as u64);
        }
        if let Some(name) = f.name.as_deref().filter(|s| !s.is_empty()) {
            put_str(&mut body, name);
        }
        // Only written when the frame was annotated, so a frame without one costs a single
        // bit and nothing else - the same trade the other optional fields make.
        if let Some(anchor) = &f.anchor {
            let mut encoded = Vec::new();
            anchor.encode(&mut encoded);
            put_varint(&mut body, encoded.len() as u64);
            body.extend_from_slice(&encoded);
        }
    }

    // Bodies sorted by (idx, generation) for determinism; the handle is split into two variable-length parts.
    let mut bodies: Vec<&ArchivedBody> = a.bodies.iter().collect();
    bodies.sort_by_key(|b| b.handle.into_raw_parts());
    put_varint(&mut body, bodies.len() as u64);
    let mut prev_idx = 0u64;
    for b in &bodies {
        let (idx, generation) = b.handle.into_raw_parts();
        let cur = idx as u64;
        put_varint(&mut body, cur.saturating_sub(prev_idx));
        prev_idx = cur;
        put_varint(&mut body, generation as u64);
        put_varint(&mut body, b.frame.index() as u64 + 1);
        body.push(body_type_code(b.body_type));
        put_vec3(&mut body, b.position.to_vector());
        put_vec3(&mut body, b.velocity);
    }

    // --- Tail: body angular-velocity section (v5) ---
    //
    // Kept in the tail instead of widening each body record: a v4 archive then
    // needs not a single changed byte in its body records, and the decoder reads
    // this section only when the version says it exists. Same pattern as the
    // arena section in world_store.
    //
    // Only non-zero entries are written — nearly every body does not spin, so the
    // whole section is usually two bytes (presence flag + zero count).
    body.push(ANGVEL_SECTION_PRESENT);
    let spinning: Vec<&ArchivedBody> = bodies
        .iter()
        .copied()
        .filter(|b| b.angular_velocity != Vector::ZERO)
        .collect();
    put_varint(&mut body, spinning.len() as u64);
    let mut prev_spin = 0u64;
    for b in spinning {
        let (idx, generation) = b.handle.into_raw_parts();
        put_varint(&mut body, (idx as u64).saturating_sub(prev_spin));
        prev_spin = idx as u64;
        put_varint(&mut body, generation as u64);
        put_vec3(&mut body, b.angular_velocity);
    }

    // --- Tail: body-class section (v7) ---
    //
    // Same idiom: a body record is untouched, and only bodies the host actually classified are
    // written. An unclassified world therefore costs two bytes (flag + zero count), and an older
    // program never sees the section at all because the version gates it.
    body.push(BODY_CLASS_SECTION_PRESENT);
    let classed: Vec<&ArchivedBody> = bodies
        .iter()
        .copied()
        .filter(|b| b.class.is_some())
        .collect();
    put_varint(&mut body, classed.len() as u64);
    let mut prev_class = 0u64;
    for b in classed {
        let (idx, generation) = b.handle.into_raw_parts();
        put_varint(&mut body, (idx as u64).saturating_sub(prev_class));
        prev_class = idx as u64;
        put_varint(&mut body, generation as u64);
        let class = b.class.expect("filtered to classified bodies");
        body.push(class.tag());
        match class {
            crate::body_role::BodyClass::Star { system } => {
                put_varint(&mut body, system.index() as u64 + 1);
            }
            crate::body_role::BodyClass::Planet { system, class } => {
                put_varint(&mut body, system.index() as u64 + 1);
                if let crate::star_system::PlanetClass::SingleStar { star } = class {
                    put_varint(&mut body, star as u64);
                }
            }
            crate::body_role::BodyClass::Satellite { primary } => {
                put_varint(&mut body, primary.index() as u64 + 1);
            }
            crate::body_role::BodyClass::Comet { system }
            | crate::body_role::BodyClass::Asteroid { system } => {
                put_varint(&mut body, system.index() as u64 + 1);
            }
        }
    }

    let mut out = Vec::with_capacity(body.len() + 15);
    out.extend_from_slice(&DOMAIN_ARCHIVE_MAGIC.to_le_bytes());
    out.extend_from_slice(&DOMAIN_ARCHIVE_VERSION.to_le_bytes());
    out.push(0); // reserved
    let checksum_at = out.len();
    out.extend_from_slice(&[0u8; 8]);
    out.extend_from_slice(&body);
    let sum = fnv1a64(&body);
    out[checksum_at..checksum_at + 8].copy_from_slice(&sum.to_le_bytes());
    (out, naive)
}

fn corrupt(what: &'static str) -> Error {
    Error::new(ErrorKind::InvalidData, what)
}

/// Decode an archive. Any structural problem returns `InvalidData` (no panic, no half a world).
pub fn decode_archive(bytes: &[u8]) -> Result<DomainArchive> {
    if bytes.len() < 15 {
        return Err(corrupt("domain archive is truncated (header)"));
    }
    let magic = u32::from_le_bytes(bytes[0..4].try_into().unwrap());
    if magic != DOMAIN_ARCHIVE_MAGIC {
        return Err(corrupt("not a domain archive (bad magic)"));
    }
    let version = u16::from_le_bytes(bytes[4..6].try_into().unwrap());
    // A range, not an equality: **a new program must read old archives** (new
    // sections are optional) and an old program must reject a newer archive (a
    // missing section cannot be reconstructed). An equality check would turn
    // every added section into "all existing archives are dead".
    if !(DOMAIN_ARCHIVE_MIN_VERSION..=DOMAIN_ARCHIVE_VERSION).contains(&version) {
        return Err(corrupt("unsupported domain archive version"));
    }
    // Since v5 the body angular velocities live in the tail; older archives have
    // no such section.
    let has_angvel_section = version >= 5;
    // Since v7 the tail also carries the declared body classes.
    let has_class_section = version >= 7;
    let stored_sum = u64::from_le_bytes(bytes[7..15].try_into().unwrap());
    let body = &bytes[15..];
    if fnv1a64(body) != stored_sum {
        return Err(corrupt("domain archive checksum mismatch"));
    }

    let mut pos = 0usize;
    // A macro rather than a closure: a closure would hold the mutable borrow of `pos` until the end of the scope, and every later
    // `pos += 1` / `body.get(pos)` would hit the borrow checker.
    macro_rules! take {
        ($what:literal) => {
            get_varint(body, &mut pos).ok_or_else(|| corrupt($what))?
        };
    }

    let edge_exp = u32::try_from(take!("edge_exp")).map_err(|_| corrupt("edge_exp"))?;
    let frame =
        FrameId::from_index(u32::try_from(take!("frame_id")).map_err(|_| corrupt("frame_id"))?);
    let timestamp = unzigzag_i64(take!("timestamp"));
    let index = DomainIndex::new(
        get_bigint(body, &mut pos).ok_or_else(|| corrupt("index.x"))?,
        get_bigint(body, &mut pos).ok_or_else(|| corrupt("index.y"))?,
        get_bigint(body, &mut pos).ok_or_else(|| corrupt("index.z"))?,
    );
    let archive_flags = *body.get(pos).ok_or_else(|| corrupt("archive flags"))?;
    pos += 1;
    if archive_flags & !ARCHIVE_HAS_NAME != 0 {
        return Err(corrupt("unknown archive flag bits"));
    }
    let name = if archive_flags & ARCHIVE_HAS_NAME != 0 {
        Some(get_str(body, &mut pos).ok_or_else(|| corrupt("domain name"))?)
    } else {
        None
    };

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
        if flags & !FRAME_FLAGS_KNOWN != 0 {
            return Err(corrupt("unknown frame flag bits"));
        }
        let origin = if flags & FLAG_ORIGIN != 0 {
            Offset::from_vector(get_vec3(body, &mut pos).ok_or_else(|| corrupt("origin"))?)
        } else {
            Offset::ZERO
        };
        let rotation = if flags & FLAG_ROTATION != 0 {
            // `get_quat` instead of four bare `get_f64` calls: it rejects NaN/Inf
            // and zero-length quaternions. A NaN pose would go straight into
            // rapier, because `set_rotation` does not validate.
            get_quat(body, &mut pos).ok_or_else(|| corrupt("rotation"))?
        } else {
            Rotation::IDENTITY
        };
        let omega = if flags & FLAG_OMEGA != 0 {
            get_vec3(body, &mut pos).ok_or_else(|| corrupt("omega"))?
        } else {
            Vector::ZERO
        };
        let sector = if flags & FLAG_SECTOR != 0 {
            let x = get_i128(body, &mut pos).ok_or_else(|| corrupt("sector.x"))?;
            let y = get_i128(body, &mut pos).ok_or_else(|| corrupt("sector.y"))?;
            let z = get_i128(body, &mut pos).ok_or_else(|| corrupt("sector.z"))?;
            let e =
                u32::try_from(take!("sector_edge_exp")).map_err(|_| corrupt("sector_edge_exp"))?;
            // The same rule as the world snapshot: the semantic bound is checked **at decode time**. Leaving it to set_sector
            // would mean it only returns false, and a caller dropping the return value becomes "silently losing identity".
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
        let name = if flags & FLAG_NAME != 0 {
            Some(get_str(body, &mut pos).ok_or_else(|| corrupt("frame name"))?)
        } else {
            None
        };
        // Since v6. A v5 archive can never carry the bit (`FRAME_FLAGS_KNOWN` would have
        // rejected it), so this branch is reachable only from a v6 file.
        let anchor = if flags & FLAG_ANCHOR != 0 {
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
        let frame_raw = take!("body_frame");
        if frame_raw == 0 {
            return Err(corrupt("body_frame"));
        }
        let frame =
            FrameId::from_index(u32::try_from(frame_raw - 1).map_err(|_| corrupt("body_frame"))?);
        let code = *body.get(pos).ok_or_else(|| corrupt("body_type"))?;
        pos += 1;
        let body_type = body_type_from(code).ok_or_else(|| corrupt("body_type"))?;
        let position =
            Position::from_vector(get_vec3(body, &mut pos).ok_or_else(|| corrupt("position"))?);
        let velocity = get_vec3(body, &mut pos).ok_or_else(|| corrupt("velocity"))?;
        bodies.push(ArchivedBody {
            handle: RigidBodyHandle::from_raw_parts(
                u32::try_from(idx).map_err(|_| corrupt("body_idx_delta"))?,
                generation,
            ),
            frame,
            position,
            velocity,
            // An older archive has no angular-velocity section: zero, reported
            // through `angular_velocity_lost`.
            angular_velocity: Vector::ZERO,
            body_type,
            // Filled in below when the archive carries a v7 class section.
            class: None,
        });
    }

    // --- Tail: body angular-velocity section (v5+) ---
    //
    // Read purely by **version number**, never by "are there bytes left": v6 will
    // add another section behind this one, and guessing by length would misread it.
    let mut angular_velocity_lost = !has_angvel_section;
    if has_angvel_section {
        let flag = *body.get(pos).ok_or_else(|| corrupt("angvel_section"))?;
        pos += 1;
        match flag {
            0 => angular_velocity_lost = true,
            ANGVEL_SECTION_PRESENT => {
                let count =
                    usize::try_from(take!("angvel_count")).map_err(|_| corrupt("angvel_count"))?;
                let mut spin_idx = 0u64;
                for _ in 0..count {
                    spin_idx = spin_idx
                        .checked_add(take!("angvel_idx_delta"))
                        .ok_or_else(|| corrupt("angvel_idx_delta"))?;
                    let generation = u32::try_from(take!("angvel_generation"))
                        .map_err(|_| corrupt("angvel_generation"))?;
                    let angvel = get_vec3(body, &mut pos).ok_or_else(|| corrupt("angvel"))?;
                    // Each entry must resolve to a body read above: otherwise the
                    // section and the body table are not the same generation.
                    let handle = RigidBodyHandle::from_raw_parts(
                        u32::try_from(spin_idx).map_err(|_| corrupt("angvel_idx_delta"))?,
                        generation,
                    );
                    let slot = bodies
                        .iter_mut()
                        .find(|b| b.handle == handle)
                        .ok_or_else(|| corrupt("angvel entry refers to an unknown body"))?;
                    slot.angular_velocity = angvel;
                }
            }
            _ => return Err(corrupt("angvel_section")),
        }
    }

    // --- Tail: body-class section (v7+) ---
    //
    // Read purely by version number, exactly like the angular-velocity section: a future section
    // behind this one must not be misread as part of it.
    let mut body_class_lost = !has_class_section;
    if has_class_section {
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
                    let handle = RigidBodyHandle::from_raw_parts(
                        u32::try_from(cls_idx).map_err(|_| corrupt("cls_idx_delta"))?,
                        generation,
                    );
                    // A frame reference is stored as `index + 1`, so 0 is corruption rather
                    // than "no frame": every class names one.
                    macro_rules! take_frame {
                        ($what:literal) => {{
                            let raw = take!($what);
                            let index = raw.checked_sub(1).ok_or_else(|| corrupt($what))?;
                            FrameId::from_index(u32::try_from(index).map_err(|_| corrupt($what))?)
                        }};
                    }
                    let class = match tag {
                        0 => crate::body_role::BodyClass::Star {
                            system: take_frame!("cls_star_system"),
                        },
                        1 => crate::body_role::BodyClass::Planet {
                            system: take_frame!("cls_planet_system"),
                            class: crate::star_system::PlanetClass::Barycenter,
                        },
                        2 => crate::body_role::BodyClass::Planet {
                            system: take_frame!("cls_planet_system"),
                            class: crate::star_system::PlanetClass::SingleStar {
                                star: usize::try_from(take!("cls_planet_star"))
                                    .map_err(|_| corrupt("cls_planet_star"))?,
                            },
                        },
                        3 => crate::body_role::BodyClass::Satellite {
                            primary: take_frame!("cls_satellite"),
                        },
                        4 => crate::body_role::BodyClass::Comet {
                            system: take_frame!("cls_comet"),
                        },
                        5 => crate::body_role::BodyClass::Asteroid {
                            system: take_frame!("cls_asteroid"),
                        },
                        _ => return Err(corrupt("cls_tag")),
                    };
                    // The entry must resolve to a body read above, or the section and the body
                    // table are not the same generation.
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

    // No trailing bytes are allowed: extra ones mean the version or layout does not match, and an error is preferable.
    if pos != body.len() {
        return Err(corrupt("trailing bytes after domain archive body"));
    }

    // Since v6: how far each exact anchor is from the f64 origin the world will actually hold.
    // Reported instead of hidden, for the same reason `angular_velocity_lost` exists: the
    // caller has to be able to tell "this frame is exactly where the archive says" from "this
    // frame is on the f64 grid and the archive knows better".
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

    // A checksum proves byte integrity, not that references describe a subtree.
    // The archive root is the one boundary with no archived parent; every other
    // edge must point backward to an earlier archived frame, and every body must
    // name a frame in this domain. Frame IDs and handles are delta-coded, but a
    // zero delta would otherwise admit duplicate records.
    let root_count = frames.iter().filter(|entry| entry.id == frame).count();
    if root_count != 1 || frames.is_empty() {
        return Err(corrupt("domain root is missing or duplicated"));
    }
    let mut seen = std::collections::BTreeSet::new();
    let mut depths = std::collections::BTreeMap::new();
    for entry in &frames {
        if !seen.insert(entry.id) {
            return Err(corrupt("duplicate frame id"));
        }
        if entry.id == frame {
            if entry.parent.is_some() {
                return Err(corrupt("domain root has an in-subtree parent"));
            }
            depths.insert(entry.id, 0usize);
        } else {
            let parent = entry
                .parent
                .filter(|parent| seen.contains(parent))
                .ok_or_else(|| corrupt("frame parent is missing or not earlier in the subtree"))?;
            let depth = depths.get(&parent).copied().unwrap_or(usize::MAX) + 1;
            if depth > crate::frames::MAX_FRAME_DEPTH as usize {
                return Err(corrupt("frame subtree exceeds maximum depth"));
            }
            depths.insert(entry.id, depth);
        }
    }
    let frame_ids: std::collections::BTreeSet<_> = frames.iter().map(|f| f.id).collect();
    let mut body_handles = std::collections::BTreeSet::new();
    if bodies.iter().any(|entry| {
        let parts = entry.handle.into_raw_parts();
        !frame_ids.contains(&entry.frame) || !body_handles.insert(parts)
    }) {
        return Err(corrupt(
            "body frame is missing or body handle is duplicated",
        ));
    }

    Ok(DomainArchive {
        frame,
        timestamp,
        index,
        edge_exp,
        name,
        frames,
        bodies,
        angular_velocity_lost,
        anchor_rounding_m,
        body_class_lost,
    })
}
/// One domain catch-up run.
///
/// Distinct from [DomainRestoreReport] on purpose: that one covers "restore and
/// optionally catch up", this one is the catch-up step alone, which can also be
/// called directly (without a restore) to bring a lagging domain forward.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CatchUpOutcome {
    /// How many steps were actually attempted (`0` = nothing was done).
    pub steps: u32,
    /// Whether the step count was clamped by
    /// [crate::world::MAX_CATCH_UP_STEPS] (i.e. the backlog was not consumed).
    pub truncated: bool,
    /// Effective sub-step length in seconds (`0` = nothing was done).
    pub sub_dt: f64,
    /// Whether every attempted step actually advanced the world.
    ///
    /// `false` means at least one step was rejected (for example because the
    /// derived sub-step exceeded `MAX_STEP_DT`), so the backlog was **not**
    /// consumed even though `steps > 0`. A host that only looked at `steps`
    /// would wrongly conclude the domain is current.
    pub caught_up: bool,
}

impl CatchUpOutcome {
    /// Nothing was done.
    pub fn none() -> Self {
        Self {
            steps: 0,
            truncated: false,
            sub_dt: 0.0,
            caught_up: true,
        }
    }

    /// Whether at least one step was attempted.
    pub fn moved(&self) -> bool {
        self.steps > 0
    }
}
