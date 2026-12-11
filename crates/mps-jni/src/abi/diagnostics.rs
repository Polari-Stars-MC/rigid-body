//! `abi` / `diagnostics` / `abi`: 7 JNI entries.
//!
//! Purpose: error, ABI, version and capability reporting.
//! Domain: the MPS module the entries drive.
//!
//! `tyndallSourceAbiVersion` is a *sub-surface* version: the scattering entries
//! take a parameter list whose meaning is fixed by that number, so a host reads
//! it before it trusts the spectral call it is about to make.

use crate::prelude::*;

jni!(int abiVersion(){ abi::abi_version() as jint });

jni!(boolean abiSupportsFfm() { abi::abi_supports_ffm().0 as jbyte });

jni!(boolean abiSupportsJni() { abi::abi_supports_jni().0 as jbyte });

jni!(int abiLastErrorCode() { er::last_error_code() as jint });

jni!(void abiClearLastError() { er::last_error_clear(); });

// Version of the `tyndall_*` parameter contract (currently 2).
jni!(int tyndallSourceAbiVersion() { ts::tyndall_source_abi_version() as jint });

#[unsafe(export_name = "Java_org_polaris2023_mps_MPSNative_abiLastErrorMessage")]
#[allow(non_snake_case)]
pub extern "system" fn abiLastErrorMessage(env: JNIEnv, _class: jclass) -> jstring {
    // Same panic barrier as the `jni!` macro: `null` is the failure sentinel
    // for a `jstring`, so the guard answers with it after reporting
    // `ERR_INTERNAL`. `new_string` only needs `&self`, so the shared `env`
    // reference is handed to the guard closure as-is.
    crate::er::ffi_guard(std::ptr::null_mut(), || {
        let ptr = er::last_error_message();
        if ptr.is_null() {
            return std::ptr::null_mut();
        }
        let message = unsafe { std::ffi::CStr::from_ptr(ptr) }
            .to_string_lossy()
            .into_owned();
        env.new_string(message)
            .map(|value| value.as_raw())
            .unwrap_or(std::ptr::null_mut())
    })
}
