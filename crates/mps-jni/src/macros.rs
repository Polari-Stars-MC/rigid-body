//! The three entry macros and the query-filter argument expansion.
//!
//! They are `macro_rules!` with `#[macro_use]`, so every leaf module declared after
//! `#[macro_use] mod macros;` in `lib.rs` can expand them.
//!
//! Every entry body runs inside `crate::er::ffi_guard` — the one panic barrier
//! shared with the C ABI (`mps_core::rapier::error::ffi_guard`), so a panic can
//! never unwind across the `extern "system"` boundary: it becomes
//! `set_error(ERR_INTERNAL, "internal panic")` plus the `@default` value.

macro_rules! jni {
    (@ty long) => { jlong };
    (@ty boolean) => { jbyte };
    (@ty byte_array) => { jbyteArray };
    (@ty double) => { jdouble };
    (@ty int) => { jint };
    (@ty void) => { () };
    (@ty double_array) => { jdoubleArray };
    (@ty long_array) => { jlongArray };
    (@ty bool_array) => { jbooleanArray };
    (@ty String) => { jstring };
    // A Java reference type that is neither a string nor an array. The
    // event-listener setters hand a Java object (the listener) to the C event
    // slots, and `JObject<'_>` is the JNI handle for exactly that. Keeping the
    // kind in this table is what lets `jni_e_c!` (whose `@ty` arm delegates
    // here) declare those entries, and what lets `gen_java_natives` derive
    // their Java signature instead of the fixture maintaining a second copy.
    //
    // There is deliberately no `@default Object` arm: no entry returns a
    // reference, so a return kind without a default fails to compile instead of
    // answering with a placeholder of the wrong type.
    (@ty Object) => { JObject<'_> };
    // Java-side failure contract: uniformly -1 (0 is a valid handle/index)
    (@default long) => { -1i64 };
    (@default boolean) => { 0 };
    (@default byte_array) => { std::ptr::null_mut() };
    (@default double) => { -1.0f64 };
    (@default int) => { -1i32 };
    (@default void) => { () };
    (@default double_array) => { std::ptr::null_mut() };
    (@default long_array) => { std::ptr::null_mut() };
    (@default bool_array) => { std::ptr::null_mut() };
    (@default String) => { std::ptr::null_mut() };
    ($ret:ident $method:ident ( $($kind:ident $arg:ident),* ) $body:block) => {
        #[unsafe(export_name = concat!(
            "Java_org_polaris2023_mps_MPSNative_",
            stringify!($method)
        ))]
        #[allow(non_snake_case)]
        pub extern "system" fn $method(_env: JNIEnv, _class: jclass, $($arg: jni!(@ty $kind)),*) -> jni!(@ty $ret) {
            // The panic barrier: `ffi_guard` reports `ERR_INTERNAL` /
            // "internal panic" and answers with `@default $ret` on a panic.
            // The full path is deliberate — a bare `er::` would mean whatever
            // the expansion site happens to import; `crate::er` does not.
            crate::er::ffi_guard(jni!(@default $ret), || $body)
        }
    };
}

macro_rules! jni_e_c {
    // Delegate the shared @ty / @default table to `jni!`, only adding the two
    // extras (`env` / `class`) that `jni_e_c` needs but `jni!` does not provide.
    // Keeps the two macros' type tables in lockstep — the shared table stays
    // the one `jni!` owns.
    (@ty env) => { JNIEnv };
    (@ty class) => { jclass };
    (@ty $kind:ident) => { jni!(@ty $kind) };
    (@default $kind:ident) => { jni!(@default $kind) };
    ($ret:ident $method:ident ( $($kind:ident $arg:ident),* ) $body:block) => {
        #[unsafe(export_name = concat!(
            "Java_org_polaris2023_mps_MPSNative_",
            stringify!($method)
        ))]
        #[allow(non_snake_case)]
        pub extern "system" fn $method( $($arg: jni_e_c!(@ty $kind)),*) -> jni_e_c!(@ty $ret) {
            // Same panic barrier as `jni!`, reached through the full path.
            crate::er::ffi_guard(jni_e_c!(@default $ret), || $body)
        }
    };
}

macro_rules! jni_space {
    // Same shape as `jni!`: after the orbit and rigid-body physics merge both go through one Java class,
    // and the export prefix is uniformly `Java_org_polaris2023_mps_MPSNative_`.
    (@ty $kind:ident) => { jni!(@ty $kind) };
    (@default $kind:ident) => { jni!(@default $kind) };
    ($ret:ident $method:ident ( $($kind:ident $arg:ident),* ) $body:block) => {
        #[unsafe(export_name = concat!(
            "Java_org_polaris2023_mps_MPSNative_",
            stringify!($method)
        ))]
        #[allow(non_snake_case)]
        pub extern "system" fn $method(_env: JNIEnv, _class: jclass, $($arg: jni_space!(@ty $kind)),*) -> jni_space!(@ty $ret) {
            // Same panic barrier as `jni!`, reached through the full path.
            crate::er::ffi_guard(jni_space!(@default $ret), || $body)
        }
    };
}

macro_rules! query_filter_args {
    ($flags:ident,$memberships:ident,$filter:ident,$use_groups:ident,$exclude_collider:ident,$use_exclude_collider:ident,$exclude_rigid_body:ident,$use_exclude_rigid_body:ident) => {
        qfilter(
            $flags,
            $memberships,
            $filter,
            $use_groups,
            $exclude_collider,
            $use_exclude_collider,
            $exclude_rigid_body,
            $use_exclude_rigid_body,
        )
    };
}
