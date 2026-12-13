//! `rapier` / `gpu`: 4 JNI entries.
//!
//! Purpose: registering the loadable GPU backend library the whole process shares.
//! Domain: the MPS module the entries drive.
//!
//! GPU support ships as a separate library, so the host has to say where it is: a JVM that
//! bundles it somewhere the loader search order would never look passes the path to
//! `gpuRegisterLibrary`, and an embedder that cannot hand out a real file path (a library
//! shipped inside a JAR or another archive) passes the image itself to
//! `gpuRegisterLibraryBytes`. Registration is one-way for the lifetime of the process: once
//! a library is loaded it stays mapped and is **never** unloaded, so a failed or repeated
//! registration cannot leave the process with half-cleared GPU state. Whether a backend is
//! usable afterwards is `gpuAvailable`; what it is called is read out through
//! `gpuCopyBackendName`.

use crate::prelude::*;

// Is a GPU backend registered and usable right now? `1` = yes, `0` = no. Absence is not an
// error (the pipelines simply stay on the CPU), so nothing is written to the error slot here.
jni!(boolean gpuAvailable() {
    Bool::from(mps_core::rapier::gpu::available()).0 as jbyte
});

// Register the GPU library a JVM ships outside the loader search order, by real file path.
// Returns `1` on success and `0` on failure; the loader's own reason is copied into the
// crate's error slot first, so a Java caller can read the message back through the
// diagnostics entries instead of guessing from the boolean.
//
// `jni_e_c!` rather than `jni!`: reaching the JVM to turn the `jstring` into Rust text needs
// the entry's own `env`, and `jni!` introduces its parameters inside the macro, where
// `macro_rules!` hygiene hides them from the body. Declaring `env`/`class` at the call site is
// the crate's established form for exactly this case (see `cosmosFrameSetName`), and the
// exported symbol and Java signature are identical either way.
jni_e_c!(boolean gpuRegisterLibrary(env _env, class _class, String path) {
    let Some(text) = crate::helper::jstring_to_string(_env, path) else {
        er::set_error(
            er::ERR_INVALID_ARGUMENT,
            "GPU library path is not a valid Java string",
        );
        return 0;
    };
    match mps_core::rapier::gpu::register_library(std::path::Path::new(&text)) {
        Ok(()) => 1,
        Err(message) => {
            // Same code the C entry uses for a file the loader refuses: the failure
            // is "this host cannot use that library", not a bad argument shape.
            er::set_error(er::ERR_UNSUPPORTED, &message);
            0
        }
    }
});

// Register the GPU library from an in-memory image, for an embedder that cannot produce a
// real file path for it. `name` is the label the loader and the diagnostics report use. A
// shared library can only be mapped from a file, so the image is unpacked once into a
// temporary that stays in place for the rest of the process - the mapping keeps it alive.
// The `byte[]` is copied out before the registration runs, so the caller may reuse the array
// immediately. Failure contract: `0` plus the reason in the error slot.
//
// `jni_e_c!` for the same reason as `gpuRegisterLibrary`: both arguments have to be read
// through the JVM.
jni_e_c!(boolean gpuRegisterLibraryBytes(env _env, class _class, byte_array bytes, String name) {
    // The byte array is read first: `jbytearray_to_array` only borrows the env, while
    // `jstring_to_string` consumes it.
    let Some(image) = jbytearray_to_array(&_env, bytes) else {
        er::set_error(
            er::ERR_INVALID_ARGUMENT,
            "GPU library image is not a readable Java byte array",
        );
        return 0;
    };
    let Some(label) = crate::helper::jstring_to_string(_env, name) else {
        er::set_error(
            er::ERR_INVALID_ARGUMENT,
            "GPU library name is not a valid Java string",
        );
        return 0;
    };
    match mps_core::rapier::gpu::register_library_bytes(&image, &label) {
        Ok(()) => 1,
        Err(message) => {
            er::set_error(er::ERR_UNSUPPORTED, &message);
            0
        }
    }
});

// Copy the backend name of the registered GPU library into the caller's buffer, with the
// same two-phase contract as `softPipelineCopyGpuName`: a null buffer or `capacity == 0`
// reads no bytes and only reports how many the caller has to allocate (the text plus its
// terminating NUL); with room, the text is copied, NUL-terminated and the same required
// count is returned. `0` means there is no name to read (no library registered), with the
// reason left in the error slot like the neighbouring copies.
jni!(int gpuCopyBackendName(long buf, int capacity) {
    mps_core::rapier::gpu::gpu_copy_backend_name(pm::<u8>(buf), checked_u32_from_jint(capacity)) as jint
});
