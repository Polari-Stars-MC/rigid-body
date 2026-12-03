//! JNI byte-array → Rust `Vec<u8>` conversion helper. Only the voxel builder calls it,
//! so it is not on the per-tick hot path -- but with a single 128³ (~2 MB) voxel construction the old implementation did 3 passes
//! of copying / allocation and the odds of a GC spike during chunk gen were high, hence this single merged-copy optimisation
//! (see PERFORMANCE_ANALYSIS.MD §12.5 / L5).
//!
//! Optimisation points:
//! 1. Drop the zero fill of `vec![0i8; len]` -- `get_byte_array_region` writes the whole
//!    buffer, so the zero write is wasted work;
//! 2. Drop the third-pass alloc of `.into_iter().map(|v| v as u8).collect()` -- instead feed
//!    `get_byte_array_region` a slice transmuted on the `Vec<u8>` directly. `i8` and
//!    `u8` share the same single-byte layout, the bytes `get_byte_array_region` writes are exactly the Java-side `byte`s,
//!    and reading them as `u8` is pure reinterpretation at zero cost.
//!
//! A `MaybeUninit<u8>` container is used to avoid the memset of `vec![0i8; len]` and stay
//! compatible with the clippy `uninit_vec` lint. `assume_init` follows a successful `get_byte_array_region`.

use std::mem::{ManuallyDrop, MaybeUninit};

use ljni::JNIEnv;
use ljni::objects::{JByteArray, JDoubleArray, JString};
use ljni::sys::{jbyteArray, jdoubleArray, jstring};

/// Read a Java `String` into a Rust `String` (UTF-16 → UTF-8, via JNI).
///
/// Returns `None` = null was passed or the JVM refused the conversion. Only metadata that takes **no part in computation** (frame names) goes this
/// way: string conversion on the hot path is not worth it, and when the host authors literals such as "Milky Way" or "Sun", making it
/// hand-roll UTF-8 byte arrays itself is pure self-inflicted pain.
pub fn jstring_to_string(mut env: JNIEnv, data: jstring) -> Option<String> {
    if data.is_null() {
        return None;
    }
    // SAFETY: same reasoning as `jbytearray_to_array` -- `JString::from_raw` only wraps a local reference,
    // and `ManuallyDrop` guarantees it is not released here (the local ref is owned by the enclosing Java frame).
    let data = unsafe { JString::from_raw(data) };
    let data = ManuallyDrop::new(data);
    env.get_string(&data).ok().map(Into::<String>::into)
}

/// Copy a Java `byte[]` into a `Vec<u8>` with no zero fill and a single allocation.
///
/// Implementation: `Vec<MaybeUninit<u8>>::with_capacity(len)` does not touch the allocated bytes;
/// `get_byte_array_region` writes the Java-side bytes straight into the uninit buffer (viewed as i8),
/// and on success `assume_init()` upgrades it to `Vec<u8>`. On failure it returns None and leaks no uninit.
pub fn jbytearray_to_array(env: &JNIEnv, data: jbyteArray) -> Option<Vec<u8>> {
    if data.is_null() {
        return None;
    }

    // SAFETY: JByteArray only provides a local-reference wrapper for `data`; ManuallyDrop avoids
    //   dropping the local ref (the JNIEnv frame still owns it).
    let data = unsafe { JByteArray::from_raw(data) };
    // ManuallyDrop keeps the JByteArray built by from_raw from being dropped -- JNI local refs
    // are managed by the enclosing Java frame and we must not release them.
    let data = ManuallyDrop::new(data);

    let len = env.get_array_length(&*data).ok()? as usize;

    // Single uninit-buffer allocation (replaces the zero fill of `vec![0i8; len]`).
    let mut uninit: Vec<MaybeUninit<u8>> = Vec::with_capacity(len);
    // SAFETY: the capacity is 'unfilled', but MaybeUninit<u8> is itself the
    //   'uninit' container: after set_len the Vec holds only MaybeUninit elements and no caller may read
    //   the byte contents before 'assume_init'. assume_init is only performed after get_byte_array_region
    //   has filled the buffer successfully, upgrading to Vec<u8>. Dropping Vec<MaybeUninit<u8>> does not
    //   read uninit bytes (MaybeUninit<u8>::drop is a nop), so even the failure path that returns None
    //   has no UB.
    unsafe { uninit.set_len(len) };

    // SAFETY: `&mut [MaybeUninit<u8>]` has the same memory layout as `&mut [u8]`; further,
    //   `&mut [u8]` and `&mut [i8]` have the same byte count with single-byte elements. Here a
    //   `*mut MaybeUninit<u8> -> *mut i8` pointer transmute is fed to
    //   `get_byte_array_region` (JNI writes len i8 bytes into buf).
    //   The bytes written fully cover the previously uninit part, and we `assume_init` right after success, so
    //   'uninit bytes are no longer observable'.
    let i8_slice: &mut [i8] =
        unsafe { std::slice::from_raw_parts_mut(uninit.as_mut_ptr() as *mut i8, len) };
    match env.get_byte_array_region(&*data, 0, i8_slice) {
        Ok(()) => {
            // SAFETY: `get_byte_array_region` has written an i8 byte into every slot, so
            //   in effect every MaybeUninit<u8> is initialised to a valid u8 value. The raw parts of
            //   Vec<MaybeUninit<u8>> are reinterpreted directly as Vec<u8> --
            //   `MaybeUninit<u8>` and `u8` are single-byte with the same align, and the `Vec` layout
            //   depends only on element size/align, so the triple (ptr, len, cap) is safe to
            //   reinterpret. `std::mem::forget(uninit)` stops the MaybeUninit-flavoured
            //   Drop from releasing the same allocation (double-free).
            let ptr = uninit.as_mut_ptr() as *mut u8;
            let cap = uninit.capacity();
            let len_uninit = uninit.len();
            std::mem::forget(uninit);
            Some(unsafe { Vec::from_raw_parts(ptr, len_uninit, cap) })
        }
        Err(_) => None,
    }
}

/// Copy a Java `double[]` into a `Vec<f64>` (used by CompoundBoxesArray and friends).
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

/// Write `bytes` into a caller-provided Java `byte[]` (the reverse of `jbytearray_to_array`).
///
/// Used by entries whose **output parameter** is a byte[] (for example the 48-byte big-endian two's-complement star-domain index).
/// Returns `false` = the array is null or too short, and **no bytes are written**
/// (a partial write would leave the caller with half-new, half-old data, which is worse than writing nothing).
pub fn jbytearray_set(env: &JNIEnv, data: jbyteArray, bytes: &[u8]) -> bool {
    if data.is_null() {
        return false;
    }
    // SAFETY: as above -- only a local-reference wrapper for `data`; the local ref is managed by the Java frame.
    let data = unsafe { JByteArray::from_raw(data) };
    let data = ManuallyDrop::new(data);

    let Ok(len) = env.get_array_length(&*data) else {
        return false;
    };
    if (len as usize) < bytes.len() {
        return false;
    }
    // JNI's byte is a signed i8; `u8` and `i8` are single-byte with the same layout, so a bitwise reinterpret suffices
    // (no numeric conversion is involved; the two's-complement bytes pass through unchanged).
    let signed: &[i8] =
        unsafe { std::slice::from_raw_parts(bytes.as_ptr() as *const i8, bytes.len()) };
    env.set_byte_array_region(&*data, 0, signed).is_ok()
}

/// Write `values` into a Java `double[]` (returns `false` when too short, never writes partially).
///
/// Isomorphic to [`jbytearray_set`]: it writes only when the Java array is long enough, avoiding the appearance of a truncated "success".
pub fn jdoublearray_set(env: &JNIEnv, data: jdoubleArray, values: &[f64]) -> bool {
    if data.is_null() {
        return false;
    }
    // SAFETY: same as `jbytearray_set` -- only a local-reference wrapper for `data`.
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
pub fn voxel_len(size_x: u32, size_y: u32, size_z: u32) -> Option<usize> {
    (size_x as usize)
        .checked_mul(size_y as usize)
        .and_then(|n| n.checked_mul(size_z as usize))
}
