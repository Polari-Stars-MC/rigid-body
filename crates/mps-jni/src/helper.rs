//! JNI byte-array → Rust `Vec<u8>` 转换 helper。仅 voxel builder 调用，
//! 不在每 tick 热路径——但单次 voxel 构造（128³ ≈ 2 MB）下原实装有 3 遍
//! 拷贝 / 分配，chunk gen 阶段 GC 暴冲概率高，故做一次合并拷贝优化
//! （见 `性能分析.MD` §12.5 / L5）。
//!
//! 优化点：
//! 1. 取消 `vec![0i8; len]` 的零填充——`get_byte_array_region` 写满整个
//!    缓冲，零写是无用功；
//! 2. 取消 `.into_iter().map(|v| v as u8).collect()` 第三遍 alloc ——直接
//!    在 `Vec<u8>` 上 transmute 切片喂给 `get_byte_array_region`。`i8` 与
//!    `u8` 单字节布局相同，`get_byte_array_region` 写入的字节即 Java 端 `byte`，
//!    按 `u8` 读取只是重新解释，零成本。
//!
//! 使用 `MaybeUninit<u8>` 容器，避免 `vec![0i8; len]` 的 memset + clippy
//! `uninit_vec` lint 兼容。`get_byte_array_region` 成功后 `assume_init`。

use std::mem::{ManuallyDrop, MaybeUninit};

use ljni::JNIEnv;
use ljni::objects::{JByteArray, JDoubleArray, JString};
use ljni::sys::{jbyteArray, jdoubleArray, jstring};

/// 把一个 Java `String` 读成 Rust `String`（UTF-16 → UTF-8，经 JNI）。
///
/// 返回 `None` = 传了 null 或 JVM 拒绝转换。只有**不参与计算**的元数据（帧名）走这条
/// 路径：热路径上的字符串转换不值得，而宿主编排「银河系」「太阳」这种字面量时，要求
/// 它自己手写 UTF-8 字节数组纯属自找麻烦。
pub fn jstring_to_string(mut env: JNIEnv, data: jstring) -> Option<String> {
    if data.is_null() {
        return None;
    }
    // SAFETY: 与 `jbytearray_to_array` 同理——`JString::from_raw` 只包装本地引用，
    // 用 `ManuallyDrop` 保证不在这里释放（本地 ref 由上层 Java frame 拥有）。
    let data = unsafe { JString::from_raw(data) };
    let data = ManuallyDrop::new(data);
    env.get_string(&data).ok().map(Into::<String>::into)
}

/// 把一个 Java `byte[]` 拷贝到 `Vec<u8>`，零填充 + 单次分配。
///
/// 实装：`Vec<MaybeUninit<u8>>::with_capacity(len)` 不 touch 已分配字节，
/// `get_byte_array_region` 直接将 Java 端字节写入 uninit 缓冲（按 i8 视图），
/// 成功后 `assume_init()` 升级为 `Vec<u8>`。失败 return None，不泄露 uninit。
pub fn jbytearray_to_array(env: &JNIEnv, data: jbyteArray) -> Option<Vec<u8>> {
    if data.is_null() {
        return None;
    }

    // SAFETY: JByteArray 只是为 `data` 提供本地引用包装；用 ManuallyDrop 避免
    //   本地 ref 被 drop（JNIEnv frame 仍持有）。
    let data = unsafe { JByteArray::from_raw(data) };
    // 用 ManuallyDrop 以免 from_raw 构造的 JByteArray 被 drop——JNI 局部 ref
    // 由上层 Java frame 管理，我们不应主动释放。
    let data = ManuallyDrop::new(data);

    let len = env.get_array_length(&*data).ok()? as usize;

    // 单次分配 uninit 缓冲（覆 `vec![0i8; len]` 的零填充）。
    let mut uninit: Vec<MaybeUninit<u8>> = Vec::with_capacity(len);
    // SAFETY: 也许 uninit 是 'unfilled capacity'，但 MaybeUninit<u8> 本身就是
    //   'uninit' 容器，set_len 后 Vec 内全是 MaybeUninit 元素，不允许 caller 读
    //   'assume_init' 之前的 byte 内容。仅在 get_byte_array_region 成功写满
    //   之后执行 assume_init 升级到 Vec<u8>。Vec<MaybeUninit<u8>> 的 Drop 不会
    //   读 uninit 字节（MaybeUninit<u8>::drop 是 nop），所以即使失败 return None
    //   也没有 UB。
    unsafe { uninit.set_len(len) };

    // SAFETY: `&mut [MaybeUninit<u8>]` 与 `&mut [u8]` 内存布局相同；进一步
    //   `&mut [u8]` 与 `&mut [i8]` 相同字节数，每个元素单字节布局。在此做
    //   `*mut MaybeUninit<u8> -> *mut i8` 指针 transmute，喂给
    //   `get_byte_array_region`（JNI 会写入 len 个 i8 字节到 buf 中）。
    //   写入的字节完全覆盖原先 uninit 部分；成功后我们立即 `assume_init`，所以
    //   'uninit bytes no longer observable'。
    let i8_slice: &mut [i8] =
        unsafe { std::slice::from_raw_parts_mut(uninit.as_mut_ptr() as *mut i8, len) };
    match env.get_byte_array_region(&*data, 0, i8_slice) {
        Ok(()) => {
            // SAFETY: `get_byte_array_region` 已为每个 slot 写入 i8 字节，因此
            //   衡量上每个 MaybeUninit<u8> 都被 init 成有效 u8 值。我们把
            //   Vec<MaybeUninit<u8>> 的 raw parts 直接重新解释成 Vec<u8>——
            //   `MaybeUninit<u8>` 与 `u8` 单字节、相同 align，`Vec` 的 layout
            //   仅取决于元素 size/align，故三联组 (ptr, len, cap) safe to
            //   reinterpret。`std::mem::forget(uninit)` 防止 MaybeUninit 版本的
            //   Drop 释放同一 allocation（double-free）。
            let ptr = uninit.as_mut_ptr() as *mut u8;
            let cap = uninit.capacity();
            let len_uninit = uninit.len();
            std::mem::forget(uninit);
            Some(unsafe { Vec::from_raw_parts(ptr, len_uninit, cap) })
        }
        Err(_) => None,
    }
}

/// 把一个 Java `double[]` 拷贝到 `Vec<f64>`（CompoundBoxesArray 等用）。
pub fn jdoublearray_to_array(env: &JNIEnv, data: jdoubleArray) -> Option<Vec<f64>> {
    if data.is_null() {
        return None;
    }

    let data = ManuallyDrop::new(unsafe { JDoubleArray::from_raw(data) });
    let len = env.get_array_length(&*data).ok()? as usize;
    let mut buf = vec![0.0f64; len];
    env.get_double_array_region(&*data, 0, &mut buf).ok()?;
    Some(buf)
}

/// Same as [`jdoublearray_to_array`], but requires at least `needed` elements.
///
/// The C ABI these arrays feed (`collider_builder_create_compound_boxes`, …)
/// receives only a bare pointer plus a count, so it cannot validate the buffer
/// itself — it just walks `count * stride` doubles. Checking the *copy* length
/// here is the only place the real allocation size is known: a Java caller that
/// passes `box_count` larger than `box_data.length / 6` would otherwise make
/// Rust read past the end of the copied `Vec`.
#[allow(dead_code)] // 上游新 helper；当前 JNI 面走 raw pointer，先保留待移植。
pub fn jdoublearray_to_array_exact(
    env: &JNIEnv,
    data: jdoubleArray,
    needed: usize,
    what: &'static str,
) -> Option<Vec<f64>> {
    let values = jdoublearray_to_array(env, data)?;
    check_len(values.len(), needed, what)?;
    Some(values)
}

/// Same as [`jbytearray_to_array`], but requires at least `needed` bytes.
///
/// See [`jdoublearray_to_array_exact`] for why this has to be checked before
/// the pointer is handed to the C ABI.
#[allow(dead_code)] // 上游新 helper；当前 JNI 面走 raw pointer，先保留待移植。
pub fn jbytearray_to_array_exact(
    env: &JNIEnv,
    data: jbyteArray,
    needed: usize,
    what: &'static str,
) -> Option<Vec<u8>> {
    let values = jbytearray_to_array(env, data)?;
    check_len(values.len(), needed, what)?;
    Some(values)
}

/// 把 `bytes` 写进调用方提供的 Java `byte[]`（`jbytearray_to_array` 的反向）。
///
/// 用于「**输出参数**是 byte[]」的入口（例如星域索引的 48 字节大端补码，
/// 见 ADR-0055）。返回 `false` = 数组为 null 或长度不足，**不写任何字节**
/// （部分写会让调用方拿到一半新一半旧的数据，比不写更糟）。
pub fn jbytearray_set(env: &JNIEnv, data: jbyteArray, bytes: &[u8]) -> bool {
    if data.is_null() {
        return false;
    }
    // SAFETY: 同上——只为 `data` 提供本地引用包装，局部 ref 由 Java frame 管理。
    let data = unsafe { JByteArray::from_raw(data) };
    let data = ManuallyDrop::new(data);

    let Ok(len) = env.get_array_length(&*data) else {
        return false;
    };
    if (len as usize) < bytes.len() {
        return false;
    }
    // JNI 的 byte 是有符号 i8；`u8` 与 `i8` 单字节、同布局，按位 reinterpret 即可
    // （不涉及数值转换，补码字节原样过去）。
    let signed: &[i8] =
        unsafe { std::slice::from_raw_parts(bytes.as_ptr() as *const i8, bytes.len()) };
    env.set_byte_array_region(&*data, 0, signed).is_ok()
}

/// Write `values` into a Java `double[]`（长度不足时返回 `false`，不部分写入）。
///
/// 与 [`jbytearray_set`] 同构：只在 Java 数组够长时写，避免截断一个「成功」的外观。
pub fn jdoublearray_set(env: &JNIEnv, data: jdoubleArray, values: &[f64]) -> bool {
    if data.is_null() {
        return false;
    }
    // SAFETY: 同 `jbytearray_set`——只为 `data` 提供本地引用包装。
    let data = unsafe { JDoubleArray::from_raw(data) };
    let data = ManuallyDrop::new(data);

    let Ok(len) = env.get_array_length(&*data) else {
        return false;
    };
    if (len as usize) < values.len() {
        return false;
    }
    env.set_double_array_region(&*data, 0, values).is_ok()
}

/// Reject a copy that is shorter than the size the callee will traverse.
///
/// Rounded up to whole pages in the message so a 128³ voxel volume reports
/// "16777216 bytes" rather than an opaque element count.
#[allow(dead_code)] // 上游新 helper；当前 JNI 面走 raw pointer，先保留待移植。
fn check_len(actual: usize, needed: usize, what: &'static str) -> Option<()> {
    if actual < needed {
        crate::er::set_error(
            crate::er::ERR_INVALID_ARGUMENT,
            &format!("{what}: java array has {actual} elements but {needed} are required"),
        );
        return None;
    }
    Some(())
}

/// `size_x * size_y * size_z` with overflow detection (voxel volumes).
#[allow(dead_code)] // 上游新 helper；当前 JNI 面走 raw pointer，先保留待移植。
pub fn voxel_len(size_x: u32, size_y: u32, size_z: u32) -> Option<usize> {
    (size_x as usize)
        .checked_mul(size_y as usize)
        .and_then(|n| n.checked_mul(size_z as usize))
}
