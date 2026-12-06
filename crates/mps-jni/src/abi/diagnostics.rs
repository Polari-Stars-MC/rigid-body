//! `abi` / `diagnostics` / `abi`: 6 JNI entries.
//!
//! Purpose: error, ABI, version and capability reporting.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(int abiVersion(){ abi::abi_version() as jint });

jni!(boolean abiSupportsFfm() { abi::abi_supports_ffm().0 as jbyte });

jni!(boolean abiSupportsJni() { abi::abi_supports_jni().0 as jbyte });

jni!(int abiLastErrorCode() { er::last_error_code() as jint });

jni!(void abiClearLastError() { er::last_error_clear(); });

#[unsafe(export_name = "Java_org_polaris2023_mps_MPSNative_abiLastErrorMessage")]
#[allow(non_snake_case)]
pub extern "system" fn abiLastErrorMessage(env: JNIEnv, _class: jclass) -> jstring {
    catch_unwind(AssertUnwindSafe(|| {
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
    }))
    .unwrap_or(std::ptr::null_mut())
}
