//! The three entry macros and the query-filter argument expansion.
//!
//! They are `macro_rules!` with `#[macro_use]`, so every leaf module declared after
//! `#[macro_use] mod macros;` in `lib.rs` can expand them.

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
            match catch_unwind(AssertUnwindSafe(|| $body)) {
                Ok(value) => value,
                Err(_) => {
                    er::set_error(er::ERR_INTERNAL, "internal panic");
                    jni!(@default $ret)
                }
            }
        }
    };
}

macro_rules! jni_e_c {
    // Delegate the shared @ty / @default table to `jni!`, only adding the two
    // extras (`env` / `class`) that `jni_e_c` needs but `jni!` does not provide.
    // Keeps the two macros' type tables in lockstep — see OPTIMIZATION.md §5.A.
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
            match catch_unwind(AssertUnwindSafe(|| $body)) {
                Ok(value) => value,
                Err(_) => {
                    er::set_error(er::ERR_INTERNAL, "internal panic");
                    jni_e_c!(@default $ret)
                }
            }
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
            match catch_unwind(AssertUnwindSafe(|| $body)) {
                Ok(value) => value,
                Err(_) => {
                    er::set_error(er::ERR_INTERNAL, "internal panic");
                    jni_space!(@default $ret)
                }
            }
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
