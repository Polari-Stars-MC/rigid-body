//! 宇宙域的**文件存档**（读存器）：卸载时把域里的一切落到磁盘，加载时读回。
//!
//! [ADR-0056] §7 的加载/卸载只把状态放在**进程内**缓存里。域多起来之后那不够：
//! 宿主重启、进程崩溃、或者同时存在几千个域时，缓存得换出去。本模块就是那层
//! 「换出去」的落点——一个域名下的**整棵子树**存成**一个文件**。
//!
//! # 「域里的一切」包括什么
//!
//! 不只是坐标。存档是**自包含**的，装的东西按「宿主看到的世界」排：
//!
//! | 内容 | 为什么必须存 |
//! | --- | --- |
//! | 帧拓扑（父帧） | 不存就只剩一堆孤立坐标，不知道谁挂在谁下面 |
//! | 层级（`FrameLevel`） | 「这是星系、那是恒星」是语义，从坐标推不出来 |
//! | **名字**（星系名/星域名/恒星名…） | 宿主靠它把帧号认成现实天体；帧图里没有别的来源 |
//! | 星域的格点元数据 | 重建时不能重新算（格参数可能已变），必须原样带回 |
//! | 每帧的 origin/rotation/omega | 权威状态（[ADR-0050]），逐位恢复 |
//! | 每体的帧内坐标/速度 + **所属帧** + 体型 | 同上；「挂在哪个帧下」也是拓扑 |
//! | **归档时刻**（`i64` 微秒） | 否则读回来只是时间胶囊，回不到「现在」 |
//!
//! 于是恢复**不要求帧已经存在**：一个空世界也能仅凭归档把这棵子树建出来。
//!
//! # 文件格式（v4）
//!
//! 紧凑的**自定义二进制**，不用 serde：结构与世界一一对应，schema 只有一份，用
//! JSON/MessagePack 只会换来体积和依赖。全部小端、无对齐填充。
//!
//! ```text
//! u32    magic "MPSD"
//! u16    version (4)
//! u8     reserved (0)
//! u64    checksum（FNV-1a 64，覆盖头之后全部字节）
//! varint edge_exp
//! varint domain_frame_id
//! varint timestamp（zigzag i64 微秒）
//! bigint index.x / index.y / index.z     （符号 1B + 长度 varint + 幅值字节）
//! u8     flags（bit0 = 有域名）
//! [varint 长度 + UTF-8]                   域名（可选）
//! varint frame_count
//!   per frame: varint id_delta
//!              varint parent_plus1（0 = 无父）
//!              varint level_plus1（0 = 未声明）
//!              u8 flags（bit0 origin / bit1 rotation / bit2 omega /
//!                        bit3 name / bit4 sector）
//!              [origin 3×f64] [rotation 4×f64] [omega 3×f64]
//!              [sector: 3×i128 + varint sector_edge_exp]
//!              [name: varint 长度 + UTF-8]
//! varint body_count
//!   per body:  varint idx_delta, varint generation, varint frame_id_plus1,
//!              u8 body_type, position 3×f64, velocity 3×f64
//! ```
//!
//! # 省空间靠什么（且**不丢一个位**）
//!
//! 坐标是 f64 且必须**逐位恢复**（[ADR-0050] 的权威状态），所以量化/有损压缩一律
//! 不用——那会让「卸载再加载」不再是恒等变换，而这正是存档唯一的正确性标准。
//!
//! 真正省下来的是四处，全部无损：
//!
//! 1. **字段省略位**：`origin == ZERO`、恒等姿态、`omega == ZERO`、无名字、无星域
//!    元数据各占 1 位，不写字节。恒等姿态一项就是 **32 字节**。
//! 2. **变长整数**：计数、帧 id 增量、父帧号、体句柄增量、时间戳都是 LEB128。帧 id
//!    连续时每个只占 1 字节（而不是 4）。
//! 3. **不做对齐填充**：没有 8 字节空洞。
//! 4. **名字按 UTF-8 原长存**：不做定长填充（名字长度差异很大，定长只会浪费）。
//!
//! 剩下的字节几乎全是 f64 本身（8 字节/个），这是无损的下界。
//!
//! # 路径
//!
//! 两种用法都存在：`save`/`load` 用库派生的确定性文件名，`save_archive_to` /
//! `load_archive_from` 用调用方给的**绝对**路径（C ABI / JNI 走这条）。相对路径
//! 一律拒绝——它的解析基准是进程工作目录，那是宿主随时会变的外部状态。
//!
//! [ADR-0050]: ../../../docs/adr/0050-frame-scoped-bodies.md
//! [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md
//! [ADR-0057]: ../../../docs/adr/0057-universe-timestamp.md

use crate::domain::DomainIndex;
use crate::frames::{FrameId, FrameLevel};
use crate::offset::{Offset, Position};
use crate::sector::SectorIndex;
use num_bigint::BigInt;
use rapier3d::prelude::{RigidBodyHandle, RigidBodyType, Rotation, Vector};
use std::fs;
use std::io::{Error, ErrorKind, Result};
use std::path::{Path, PathBuf};

/// 归档文件魔数（小端写为 `MPSD`）。
pub const DOMAIN_ARCHIVE_MAGIC: u32 = 0x4453_504D;
/// 归档格式版本。v2 起帧段带拓扑/层级/名字/星域元数据；v4 起时间戳改为 `i64` 微秒。
pub const DOMAIN_ARCHIVE_VERSION: u16 = 4;
/// 归档扩展名。
pub const DOMAIN_ARCHIVE_EXT: &str = "mpsdom";

// 帧字段存在性位。
const FLAG_ORIGIN: u8 = 1 << 0;
const FLAG_ROTATION: u8 = 1 << 1;
const FLAG_OMEGA: u8 = 1 << 2;
const FLAG_NAME: u8 = 1 << 3;
const FLAG_SECTOR: u8 = 1 << 4;
const FRAME_FLAGS_KNOWN: u8 = FLAG_ORIGIN | FLAG_ROTATION | FLAG_OMEGA | FLAG_NAME | FLAG_SECTOR;

// 归档头的域名位。
const ARCHIVE_HAS_NAME: u8 = 1 << 0;

/// 存档层错误：帧图错误或文件 IO 错误。
///
/// 分成两支而不是把 io 塞进 `FrameError`：`FrameError` 是 C ABI 错误码的来源，
/// 每个变体对应一个稳定状态码；文件 IO 不是帧图的事。
#[derive(Debug)]
pub enum StoreError {
    /// 帧图/生命周期错误（域不存在、未加载、帧缺失、拓扑对不上……）。
    Frame(crate::frames::FrameError),
    /// 文件系统错误。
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

/// 归档里的**一帧**：拓扑 + 语义 + 状态，四样齐了才能重建。
#[derive(Clone, Debug, PartialEq)]
pub struct ArchivedFrame {
    /// 帧号。
    pub id: FrameId,
    /// 父帧；`None` = 这棵子树里没有父（域帧本身，或一个孤儿根）。
    pub parent: Option<FrameId>,
    /// 层级；`None` = 未声明。
    pub level: Option<FrameLevel>,
    /// 可读名字（星系名/星域名/恒星名…）。
    pub name: Option<String>,
    /// 原点（父帧坐标）。
    pub origin: Offset,
    /// 姿态（父帧相对）。
    pub rotation: Rotation,
    /// 角速度（父帧度量）。
    pub omega: Vector,
    /// 星域格点元数据（`i128` 索引 + 边长指数）。
    pub sector: Option<(SectorIndex, u32)>,
}

/// 归档里的**一个体**：状态 + 它挂在哪个帧下（拓扑的一部分）。
#[derive(Clone, Debug, PartialEq)]
pub struct ArchivedBody {
    /// 刚体句柄。
    pub handle: RigidBodyHandle,
    /// 所属帧。
    pub frame: FrameId,
    /// 帧内坐标（权威值）。
    pub position: Position,
    /// 帧内速度（权威值）。
    pub velocity: Vector,
    /// 体型（卸载期间被冻结成 `Fixed`，恢复时要还原）。
    pub body_type: RigidBodyType,
}

/// 一个域的完整归档（[`DomainStore::load`] 的产物）。
#[derive(Clone, Debug, PartialEq)]
pub struct DomainArchive {
    /// 域帧。
    pub frame: FrameId,
    /// **归档时刻**（宇宙时间戳，`i64` 微秒，[ADR-0057]）。
    ///
    /// 用整数存：`f64` 秒在大时刻上会丢位数，而时间戳是档案的一部分，它一旦不准，
    /// 「这个域落后了多少」就永远算不清。重载时据此算缺口，见
    /// [`CosmosWorld::domain_restore_and_catch_up_from`](crate::world::CosmosWorld::domain_restore_and_catch_up_from)。
    ///
    /// [ADR-0057]: ../../../docs/adr/0057-universe-timestamp.md
    pub timestamp: i64,
    /// 格点索引。
    pub index: DomainIndex,
    /// 边长指数。
    pub edge_exp: u32,
    /// 域名。
    pub name: Option<String>,
    /// 域子树里的所有帧（按 id 升序）。
    pub frames: Vec<ArchivedFrame>,
    /// 域子树里所有带帧体。
    pub bodies: Vec<ArchivedBody>,
}

/// 一次「读档（+ 补时间）」的结果（[ADR-0057]）。
///
/// 它把「归档时刻」与「世界现在」显式摆出来，而不是让调用方去猜：一个域被卸载了
/// 多久、这次读档补了多少，都是宿主需要知道的量。
///
/// [ADR-0057]: ../../../docs/adr/0057-universe-timestamp.md
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DomainRestoreReport {
    /// 归档里的时刻（`i64` 微秒）。
    pub archive_micros: i64,
    /// 读档时世界的时刻（`i64` 微秒）。
    pub world_micros: i64,
    /// 两者之差（微秒）；`> 0` 表示这个域「落后了」这么多。
    ///
    /// 用整数差而不是浮点差：两个 `i64` 微秒相减是精确的，而 `f64` 秒在大时刻上
    /// 相减会丢位数——那正好是「缺口」最需要精确的地方。
    pub gap_micros: i64,
    /// 是否真的做了补算。
    pub caught_up: bool,
    /// 补算用了多少步（`0` = 没补）。
    pub catch_up_steps: u32,
    /// **步数是否被 MAX_CATCH_UP_STEPS 截断**（没真正追平）。
    ///
    /// caught_up == true 只说「跑了步」，不说「追平了」。一个落后 33 天的域
    /// 在 1 秒步长下需要 280 万步，被截到 4096 步后 sub_dt 会变成几百秒——
    /// 那是一次**大步长的粗算**，不是「追上了」。宿主据此决定是继续补算
    /// （再调一次）还是接受这个近似。早期版本没有这个字段，两种情形无法区分。
    pub truncated: bool,
    /// 实际用的子步长（秒）。`0` = 没补。
    pub sub_dt: f64,
}

impl DomainRestoreReport {
    /// 缺口换算成秒（`f64`），只为显示/物理计算，**不要**再存回时间戳。
    pub fn gap_seconds(&self) -> f64 {
        crate::world::seconds_from_micros(self.gap_micros)
    }
}

/// 一次写入的统计（字节数用来验证「确实省了」）。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ArchiveStats {
    /// 落盘的字节数。
    pub bytes: usize,
    /// 若按「每个 f64/整数都写满固定宽度、名字定长 32 字节」的朴素布局会占多少字节。
    pub naive_bytes: usize,
}

impl ArchiveStats {
    /// 相对朴素布局省下的比例（`0.0..1.0`）。
    pub fn saved_ratio(&self) -> f64 {
        if self.naive_bytes == 0 {
            return 0.0;
        }
        1.0 - self.bytes as f64 / self.naive_bytes as f64
    }
}

/// 宇宙域读存器。
#[derive(Clone, Debug)]
pub struct DomainStore {
    root: PathBuf,
}

impl DomainStore {
    /// 指定根目录（只用 `save`/`load` 的派生文件名时需要）。
    pub fn new(root: impl Into<PathBuf>) -> Self {
        Self { root: root.into() }
    }

    /// 根目录。
    pub fn root(&self) -> &Path {
        &self.root
    }

    /// 该域归档文件的路径（确定性，由索引推出）。
    pub fn archive_path(&self, index: &DomainIndex, edge_exp: u32) -> Result<PathBuf> {
        let name = format!(
            "{}_{}_{}_{}.{}",
            edge_exp, index.x, index.y, index.z, DOMAIN_ARCHIVE_EXT
        );
        // 索引是整数串，正常不会含分隔符；这里再挡一次，防止将来换编码时把文件
        // 写到根目录外面（路径穿越是存档层最容易犯的错）。
        if name.contains(['/', '\\']) || name.contains("..") {
            return Err(Error::new(
                ErrorKind::InvalidInput,
                "domain index produced an unsafe archive file name",
            ));
        }
        Ok(self.root.join(name))
    }

    /// 该域是否已有归档。
    pub fn exists(&self, index: &DomainIndex, edge_exp: u32) -> bool {
        self.archive_path(index, edge_exp)
            .map(|p| p.is_file())
            .unwrap_or(false)
    }

    /// 校验一个**绝对**路径。
    ///
    /// 存档入口一律要求绝对路径：相对路径的解析基准是**进程的工作目录**，而工作
    /// 目录是宿主随时会变的外部状态。同一个域两次卸载落到不同文件、或者写到宿主
    /// 意想不到的目录，都是这种「隐式基准」造成的——所以显式拒绝，而不是替调用方
    /// 猜。空路径同样拒绝（它会退化成当前目录）。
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

    /// **写**到调用方指定的**绝对文件路径**（目录不存在会自动创建）。
    pub fn save_archive_to(&self, path: &Path, archive: &DomainArchive) -> Result<ArchiveStats> {
        Self::ensure_absolute(path)?;
        let (bytes, naive) = encode_archive(archive);
        write_atomically(path, &bytes)?;
        Ok(ArchiveStats {
            bytes: bytes.len(),
            naive_bytes: naive,
        })
    }

    /// 从调用方指定的**绝对文件路径**读回。
    pub fn load_archive_from(&self, path: &Path) -> Result<DomainArchive> {
        Self::ensure_absolute(path)?;
        decode_archive(&fs::read(path)?)
    }

    /// 删除指定绝对路径的归档。返回是否真的删掉了。
    pub fn remove_at(&self, path: &Path) -> Result<bool> {
        Self::ensure_absolute(path)?;
        match fs::remove_file(path) {
            Ok(()) => Ok(true),
            Err(e) if e.kind() == ErrorKind::NotFound => Ok(false),
            Err(e) => Err(e),
        }
    }

    /// **写**一个域的归档，文件名由索引推出（[`Self::archive_path`]）。
    pub fn save(&self, archive: &DomainArchive) -> Result<ArchiveStats> {
        let path = self.archive_path(&archive.index, archive.edge_exp)?;
        self.save_archive_to(&path, archive)
    }

    /// **读**一个域的归档（文件名由索引推出）。文件不存在返回 `NotFound`。
    pub fn load(&self, index: &DomainIndex, edge_exp: u32) -> Result<DomainArchive> {
        let path = self.archive_path(index, edge_exp)?;
        self.load_archive_from(&path)
    }

    /// 删除该域的归档。返回是否真的删掉了。
    pub fn remove(&self, index: &DomainIndex, edge_exp: u32) -> Result<bool> {
        let path = self.archive_path(index, edge_exp)?;
        self.remove_at(&path)
    }
}

/// 原子写：先写同目录 `.tmp` 再 `rename`。
///
/// 中途失败不会留下半个归档——半个归档比没有更糟，它看起来是合法的**旧**状态。
fn write_atomically(path: &Path, bytes: &[u8]) -> Result<()> {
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
    // rename 在同一目录内是原子的（POSIX 与 Windows 的 MoveFileEx 都如此）。
    fs::rename(&tmp, path).inspect_err(|_| {
        let _ = fs::remove_file(&tmp);
    })
}

// ---------------------------------------------------------------------------
// 编码原语
// ---------------------------------------------------------------------------

/// zigzag：把有符号 `i64` 映射成无符号，负值与小正整数都只占 1 字节。
pub(crate) fn zigzag_i64(v: i64) -> u64 {
    ((v << 1) ^ (v >> 63)) as u64
}

pub(crate) fn unzigzag_i64(v: u64) -> i64 {
    ((v >> 1) as i64) ^ -((v & 1) as i64)
}

/// LEB128 无符号变长整数。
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

/// LEB128 解码；越界/超 64 位/截断返回 `None`。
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

fn put_vec3(out: &mut Vec<u8>, v: Vector) {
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
/// 四元数按 ijKw 存（与 JNI/arena 的槽布局同序，避免两套顺序各自漂）。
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
    // 非有限或零模长的四元数不能代表姿态。拒绝而不是归一化——归一化会把一个
    // 损坏的值变成一个「看起来合法」的姿态，错误就被藏起来了。
    let q = Rotation::from_xyzw(x as _, y as _, z as _, w as _);
    if !x.is_finite() || !y.is_finite() || !z.is_finite() || !w.is_finite() {
        return None;
    }
    if (x * x + y * y + z * z + w * w).sqrt() < 1e-6 {
        return None;
    }
    Some(q)
}

/// 有符号幅值：`1 字节符号 + varint 长度 + 幅值字节（大端）`。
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

/// 星域索引是 `i128`：用变长（小索引只占 2 字节，定长 16 字节太浪费）。
pub(crate) fn put_i128(out: &mut Vec<u8>, v: i128) {
    let bytes = v.to_be_bytes();
    let negative = v < 0;
    // 去掉前导的符号扩展字节，只留有效幅值。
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

fn body_type_code(t: RigidBodyType) -> u8 {
    match t {
        RigidBodyType::Dynamic => 0,
        RigidBodyType::Fixed => 1,
        RigidBodyType::KinematicVelocityBased => 2,
        RigidBodyType::KinematicPositionBased => 3,
        RigidBodyType::SoftFrame => 4,
    }
}

fn body_type_from(code: u8) -> Option<RigidBodyType> {
    Some(match code {
        0 => RigidBodyType::Dynamic,
        1 => RigidBodyType::Fixed,
        2 => RigidBodyType::KinematicVelocityBased,
        3 => RigidBodyType::KinematicPositionBased,
        4 => RigidBodyType::SoftFrame,
        _ => return None,
    })
}

/// FNV-1a 64：只做**损坏检测**，不是密码学校验（防截断/位翻转，不防篡改）。
fn fnv1a64(bytes: &[u8]) -> u64 {
    let mut hash = 0xcbf2_9ce4_8422_2325u64;
    for b in bytes {
        hash ^= *b as u64;
        hash = hash.wrapping_mul(0x0000_0100_0000_01B3);
    }
    hash
}

/// 朴素布局字节数（用来量化「省了多少」）。
fn naive_len(a: &DomainArchive) -> usize {
    // 头 15 + edge_exp 4 + 域帧号 4 + 时间戳 8 + 索引 3×16 + 域名标志 1 + 域名定长 32
    // + 每帧 4(id)+4(parent)+1(level)+1(flags)+80(状态)+16(星域)+32(名字)
    // + 每体 8(句柄)+4(帧)+1(体型)+48(状态)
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
    // 时间戳是 i64 微秒：zigzag 变长（负值 = 历元之前，`0` 只占 1 字节）。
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

    // 帧按 id 升序：id 连续时增量全是 1（1 字节），且父帧一定先出现（重建友好）。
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
        // `set_rotation` 把恒等归一成 `None`，省掉恒等姿态不改变恢复结果。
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
    }

    // 体按 (idx, generation) 排（确定性）；句柄拆成两段变长。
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
        put_varint(&mut body, b.frame.index() as u64 + 1);
        body.push(body_type_code(b.body_type));
        put_vec3(&mut body, b.position.to_vector());
        put_vec3(&mut body, b.velocity);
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

/// 解码归档。任何结构性问题都返回 `InvalidData`（不 panic、不返回半个世界）。
pub fn decode_archive(bytes: &[u8]) -> Result<DomainArchive> {
    if bytes.len() < 15 {
        return Err(corrupt("domain archive is truncated (header)"));
    }
    let magic = u32::from_le_bytes(bytes[0..4].try_into().unwrap());
    if magic != DOMAIN_ARCHIVE_MAGIC {
        return Err(corrupt("not a domain archive (bad magic)"));
    }
    let version = u16::from_le_bytes(bytes[4..6].try_into().unwrap());
    if version != DOMAIN_ARCHIVE_VERSION {
        return Err(corrupt("unsupported domain archive version"));
    }
    let stored_sum = u64::from_le_bytes(bytes[7..15].try_into().unwrap());
    let body = &bytes[15..];
    if fnv1a64(body) != stored_sum {
        return Err(corrupt("domain archive checksum mismatch"));
    }

    let mut pos = 0usize;
    // 用宏而不是闭包：闭包会把 `pos` 的可变借用持续到作用域结束，后面所有
    // `pos += 1` / `body.get(pos)` 都会撞借用检查。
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
            let x = get_f64(body, &mut pos).ok_or_else(|| corrupt("rotation"))?;
            let y = get_f64(body, &mut pos).ok_or_else(|| corrupt("rotation"))?;
            let z = get_f64(body, &mut pos).ok_or_else(|| corrupt("rotation"))?;
            let w = get_f64(body, &mut pos).ok_or_else(|| corrupt("rotation"))?;
            Rotation::from_xyzw(x, y, z, w)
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
            // 与世界快照同一条规矩：语义上界在**解码期**就查。留给 set_sector
            // 的话，它只返回 false，调用方丢掉返回值就变成「静默丢身份」。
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
        frames.push(ArchivedFrame {
            id,
            parent,
            level,
            name,
            origin,
            rotation,
            omega,
            sector,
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
            body_type,
        });
    }

    // 尾部不允许有剩余字节：多了说明版本/布局对不上，宁可报错。
    if pos != body.len() {
        return Err(corrupt("trailing bytes after domain archive body"));
    }

    Ok(DomainArchive {
        frame,
        timestamp,
        index,
        edge_exp,
        name,
        frames,
        bodies,
    })
}
/// 一次**域补算**的结果。
///
/// 与 [DomainRestoreReport] 的分工：那个是「读档 + 可选补算」的整份报告，
/// 这个是补算本身的结果。分开是因为 domain_catch_up 也能被单独调用（不读档，
/// 只是把一个落后域追上来）。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CatchUpOutcome {
    /// 实际推进了多少步（`0` = 没补）。
    pub steps: u32,
    /// 步数是否被 [crate::world::MAX_CATCH_UP_STEPS] 截断（**没追平**）。
    pub truncated: bool,
    /// 实际子步长（秒）。`0` = 没补。
    pub sub_dt: f64,
}

impl CatchUpOutcome {
    /// 没做任何补算。
    pub fn none() -> Self {
        Self {
            steps: 0,
            truncated: false,
            sub_dt: 0.0,
        }
    }

    /// 是否真的推进过。
    pub fn moved(&self) -> bool {
        self.steps > 0
    }
}
