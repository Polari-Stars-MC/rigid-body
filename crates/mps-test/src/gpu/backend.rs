//! Contract test for `mps-gpu/src/backend.rs`, the dispatcher's library search
//! and symbol resolution.
//!
//! `mps-gpu` is a `cdylib` with private modules, so its search order and symbol
//! table cannot be called from this test binary. This file therefore pairs
//! source-text assertions on the real module with a verbatim mirror of the two
//! pure decisions a caller can observe - the platform file names and the
//! candidate order - so the behaviour is pinned without loading a library.
//!
//! Version 2 carries two candidates: `cann`, the Ascend NPU path that emulates
//! `f64` with three `f32` limbs, and `vulkan`, which computes `f64` natively. The
//! NPU comes first so an Ascend machine uses it by default; naming `vulkan` in
//! `MPS_GPU_BACKEND` moves the native path in front.

use std::ffi::OsString;
use std::sync::Mutex;

use mps_gpu_abi as abi;

use super::code_only;

const BACKEND_SOURCE: &str = include_str!("../../../mps-gpu/src/backend.rs");

/// Environment variable that pins one backend library (a path) or its directory.
const ENV_BACKEND_LIB: &str = "MPS_GPU_BACKEND_LIB";
/// Environment variable that orders (or restricts) the candidates by name.
const ENV_BACKEND_ORDER: &str = "MPS_GPU_BACKEND";

/// The mirror of the dispatcher's own candidate table.
const CANDIDATES: [(&str, &str); 2] = [("cann", abi::NAME_CANN), ("vulkan", abi::NAME_VULKAN)];

/// Mirror of `library_file_names` from `mps-gpu/src/backend.rs`.
///
/// Both spellings are accepted: the hyphenated stem a curated deployment ships
/// (`mps-vulkan.dll`) and the underscore form `cargo` emits (`mps_vulkan.dll`).
fn library_file_names(stem: &str) -> [String; 2] {
    let prefix = if cfg!(target_os = "windows") {
        ""
    } else {
        "lib"
    };
    let suffix = if cfg!(target_os = "windows") {
        ".dll"
    } else if cfg!(target_os = "macos") || cfg!(target_os = "ios") {
        ".dylib"
    } else {
        ".so"
    };
    [
        format!("{prefix}{stem}{suffix}"),
        format!("{prefix}{}{suffix}", stem.replace('-', "_")),
    ]
}

/// Mirror of `candidate_order`, with the environment value passed in so the
/// explicit cases do not depend on the process environment.
fn candidate_order_with(spec: Option<&str>) -> Vec<(String, String)> {
    let mut ordered: Vec<(String, String)> = Vec::new();
    if let Some(spec) = spec {
        for want in spec.split(',') {
            let want = want.trim();
            if want.is_empty() {
                continue;
            }
            if let Some((name, stem)) = CANDIDATES
                .iter()
                .find(|(name, _)| name.eq_ignore_ascii_case(want))
                && !ordered.iter().any(|(known, _)| known == name)
            {
                ordered.push((name.to_string(), stem.to_string()));
            }
        }
    }
    for (name, stem) in CANDIDATES {
        if !ordered.iter().any(|(known, _)| known == name) {
            ordered.push((name.to_string(), stem.to_string()));
        }
    }
    ordered
}

/// Mirror of `candidate_order`, reading the environment variable the dispatcher
/// reads.
fn candidate_order() -> Vec<(String, String)> {
    candidate_order_with(std::env::var(ENV_BACKEND_ORDER).ok().as_deref())
}

/// Serialises the one test that mutates `MPS_GPU_BACKEND`.
///
/// A real dispatcher loaded by another test (or by the loader mirror) reads the
/// same variable, so the mutation has to be exclusive and restored.
static ENV_LOCK: Mutex<()> = Mutex::new(());

/// Restores `MPS_GPU_BACKEND` when the test ends, including on a panic.
struct EnvGuard {
    previous: Option<OsString>,
}

impl EnvGuard {
    fn set(value: &str) -> Self {
        let previous = std::env::var_os(ENV_BACKEND_ORDER);
        // SAFETY: `ENV_LOCK` serialises this file's mutation, and `Drop` restores
        // the previous value before the guard's scope ends.
        unsafe { std::env::set_var(ENV_BACKEND_ORDER, value) };
        Self { previous }
    }
}

impl Drop for EnvGuard {
    fn drop(&mut self) {
        // SAFETY: as in `set`; the lock guard outlives this drop.
        unsafe {
            match &self.previous {
                Some(value) => std::env::set_var(ENV_BACKEND_ORDER, value),
                None => std::env::remove_var(ENV_BACKEND_ORDER),
            }
        }
    }
}

/// The two candidates, in the dispatcher's preference order, paired with the ABI
/// constants that name their library stems.
#[test]
fn the_dispatcher_offers_cann_then_vulkan() {
    let source = code_only(BACKEND_SOURCE);
    let declaration = "pub const CANDIDATES: [(&str, &str); 2]";
    let start = source
        .find(declaration)
        .expect("the dispatcher CANDIDATES table is no longer a two-entry table");
    let rest = &source[start..];
    // `rustfmt` may put the array on the next line, so the search skips to the
    // first `[` after the `=` instead of matching one exact line layout.
    let equals = rest
        .find('=')
        .expect("the CANDIDATES declaration has no initialiser");
    let after = &rest[equals + 1..];
    let open = after
        .find('[')
        .expect("the CANDIDATES initialiser is not an array");
    let body = &after[open..];
    let end = body
        .find("];")
        .expect("the dispatcher CANDIDATES table is unclosed");
    let table = &body[..end];
    assert_eq!(
        table.matches("(\"").count(),
        2,
        "the table must hold exactly two candidates: Vulkan and the Ascend NPU"
    );
    let cann = table
        .find("(\"cann\", abi::NAME_CANN)")
        .expect("the table must name `cann` through `abi::NAME_CANN`");
    let vulkan = table
        .find("(\"vulkan\", abi::NAME_VULKAN)")
        .expect("the table must name `vulkan` through `abi::NAME_VULKAN`");
    assert!(
        cann < vulkan,
        "the Ascend NPU has to precede the GPU path so an Ascend machine uses it"
    );
    assert_eq!(
        CANDIDATES,
        [("cann", abi::NAME_CANN), ("vulkan", abi::NAME_VULKAN)]
    );

    // The other backend stems are gone from the ABI, so a reference here would
    // not compile; pinning the absence keeps the stale test from being pasted
    // back with a renamed constant.
    for stale in ["NAME_WGPU", "NAME_CUDA", "NAME_OPENCL"] {
        assert!(
            !source.contains(stale),
            "the dispatcher still names the removed backend stem `{stale}`"
        );
    }
}

/// Both spellings of the backend's file name are accepted.
///
/// The curated deployment ships the hyphenated stem and `cargo` emits the
/// underscore one, so a search that understood only one of them would miss the
/// library on half of the deployments.
#[test]
fn the_two_library_spellings_are_accepted() {
    let (prefix, suffix) = if cfg!(target_os = "windows") {
        ("", ".dll")
    } else if cfg!(target_os = "macos") || cfg!(target_os = "ios") {
        ("lib", ".dylib")
    } else {
        ("lib", ".so")
    };
    for stem in [abi::NAME_VULKAN, abi::NAME_CANN] {
        let [hyphenated, underscore] = library_file_names(stem);
        assert_eq!(hyphenated, format!("{prefix}{stem}{suffix}"));
        assert_eq!(
            underscore,
            format!("{prefix}{}{suffix}", stem.replace('-', "_"))
        );
        assert_ne!(
            hyphenated, underscore,
            "the stem must contain a hyphen, or the two spellings would be the same file"
        );
    }

    // The dispatcher builds the second name by replacing the hyphens, and does
    // not keep a hand-written copy of either spelling.
    let source = code_only(BACKEND_SOURCE);
    assert!(
        source.contains("stem.replace('-', \"_\")"),
        "both the hyphenated deployment name and cargo's underscore spelling must be accepted"
    );
}

/// The default order is CANN before Vulkan, and a name in the environment moves
/// that candidate to the front without dropping or duplicating the other one.
///
/// An unknown name is ignored rather than added: a deployment that names a
/// backend this build does not know would otherwise lose the GPU entirely.
#[test]
fn the_candidate_order_puts_the_named_candidate_first() {
    let npu_first = vec![
        ("cann".to_string(), abi::NAME_CANN.to_string()),
        ("vulkan".to_string(), abi::NAME_VULKAN.to_string()),
    ];
    let gpu_first = vec![
        ("vulkan".to_string(), abi::NAME_VULKAN.to_string()),
        ("cann".to_string(), abi::NAME_CANN.to_string()),
    ];
    assert_eq!(candidate_order_with(None), npu_first);
    for spec in [
        "cann",
        "CANN",
        " cann ",
        "cann,vulkan",
        "cann,cann",
        "",
        "cuda,opencl",
    ] {
        assert_eq!(
            candidate_order_with(Some(spec)),
            npu_first,
            "MPS_GPU_BACKEND={spec:?} must keep the NPU first"
        );
    }
    for spec in [
        "vulkan",
        "VULKAN",
        " vulkan ",
        "vulkan,cann",
        "vulkan,vulkan",
    ] {
        assert_eq!(
            candidate_order_with(Some(spec)),
            gpu_first,
            "MPS_GPU_BACKEND={spec:?} must put the GPU first"
        );
    }

    let _lock = ENV_LOCK
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner());
    {
        let _guard = EnvGuard::set("vulkan");
        assert_eq!(
            candidate_order(),
            gpu_first,
            "the variable must move the named backend in front"
        );
    }
    {
        let _guard = EnvGuard::set("cuda");
        assert_eq!(
            candidate_order(),
            npu_first,
            "an unknown backend name is ignored, not appended"
        );
    }
    assert_eq!(
        candidate_order().len(),
        2,
        "the default order is CANN then Vulkan"
    );

    // The mirrored order is only a faithful mirror while the real loop keeps its
    // shape; these are the fragments the copy above depends on.
    let source = code_only(BACKEND_SOURCE);
    for fragment in [
        "for want in spec.split(',')",
        "name.eq_ignore_ascii_case(want)",
        "for (name, stem) in CANDIDATES",
        "!ordered.iter().any(|(known, _)| known == name)",
    ] {
        assert!(
            source.contains(fragment),
            "the dispatcher's candidate loop no longer contains `{fragment}`, so this \
             file's mirror is stale"
        );
    }
}

/// Every function pointer is resolved up front, and the presence check runs over
/// the ABI's own symbol list, so a backend missing one name - including an entry
/// no stage consumes yet - is rejected as a unit.
#[test]
fn the_dispatcher_resolves_every_published_symbol_as_a_unit() {
    let source = code_only(BACKEND_SOURCE);

    // The published list is enumerated here so a symbol added to the ABI forces
    // this test to change together with the dispatcher.
    let published = [
        abi::SYM_ABI_VERSION,
        abi::SYM_PROBE,
        abi::SYM_RETAIN,
        abi::SYM_RELEASE,
        abi::SYM_INFO,
        abi::SYM_HEALTHY,
        abi::SYM_LAST_ERROR,
        abi::SYM_FLUID_STEP,
        abi::SYM_SOFT_STEP,
        abi::SYM_BACKEND_NAME,
        abi::SYM_BACKEND_COUNT,
    ];
    assert_eq!(
        abi::DEVICE_SYMBOLS,
        published,
        "the test must enumerate every symbol in ABI's DEVICE_SYMBOLS"
    );
    assert_eq!(abi::DEVICE_SYMBOLS.len(), 11);
    assert!(
        !abi::DEVICE_SYMBOLS
            .iter()
            .any(|name| name.contains("rigid")),
        "version 2 has no rigid stage symbol"
    );

    // The presence check is what makes the contract the list rather than the
    // eight names the typed table happens to store: `retain` and
    // `backend_count` are part of the ABI even though no stage consumes them.
    assert!(
        source.contains("for name in abi::DEVICE_SYMBOLS"),
        "the presence check must iterate the ABI's published symbol list"
    );
    // The typed table resolves both stage entries, and they are the `_v2` names.
    for symbol in [
        "SYM_ABI_VERSION",
        "SYM_PROBE",
        "SYM_RELEASE",
        "SYM_INFO",
        "SYM_HEALTHY",
        "SYM_LAST_ERROR",
        "SYM_FLUID_STEP",
        "SYM_SOFT_STEP",
        "SYM_BACKEND_NAME",
    ] {
        let marker = format!("abi::{symbol}");
        assert!(
            source.contains(&marker),
            "the dispatcher no longer resolves `{marker}`"
        );
    }
    assert!(
        !source.contains("SYM_RIGID_STEP"),
        "the dispatcher still resolves the removed rigid stage symbol"
    );
    // An old library has to be refused before any struct is read.
    assert!(
        source.contains("version != abi::ABI_VERSION"),
        "the dispatcher must refuse a library whose ABI version differs"
    );

    assert!(
        source.contains("pub const ENV_BACKEND_LIB: &str = \"MPS_GPU_BACKEND_LIB\";"),
        "the pinned-library environment variable changed"
    );
    assert!(
        source.contains("pub const ENV_BACKEND_ORDER: &str = \"MPS_GPU_BACKEND\";"),
        "the candidate-order environment variable changed"
    );
    assert_eq!(ENV_BACKEND_LIB, "MPS_GPU_BACKEND_LIB");
    assert_eq!(ENV_BACKEND_ORDER, "MPS_GPU_BACKEND");
}
