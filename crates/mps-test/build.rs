//! Generates the ABI symbol table that `abi_symbols.rs` links against.
//!
//! The two published headers (`rigid_body.h`, `cosmos.h`) are the contract a C
//! or Java host links against, but nothing in the build proves that every name
//! they declare actually exists in the default build. It cannot: cbindgen
//! parses source *text*, so a `#[cfg(feature = "...")]` item is emitted into
//! the header even when the feature is off. A host then reads a declaration it
//! cannot link, and finds out at load time.
//!
//! This script turns every declared name into an `extern "C"` reference, which
//! makes the linker answer the question: the test binary links only when every
//! declared symbol is compiled in. That is the same information `nm` would
//! give, without requiring a symbol dumper — `dumpbin`, `nm` and `llvm-nm` are
//! all platform-specific and none of them is guaranteed to exist on a dev box.
//!
//! Names that are deliberately absent from the default build are listed in
//! `FEATURE_GATED` with the feature that provides them. The companion test
//! asserts each entry still appears in a header, so the allowlist cannot rot
//! into a list of names nobody declares any more.

use std::collections::BTreeSet;
use std::fmt::Write as _;
use std::path::PathBuf;

/// Headers under `crates/`, relative to this crate's manifest directory.
const HEADERS: [&str; 2] = [
    "../mps-core/include/rigid_body.h",
    "../mps-cosmos/include/cosmos.h",
];

/// Symbols the headers declare but the default build does not compile.
///
/// Every entry is an ABI promise that only holds when the corresponding
/// feature is enabled. Adding a name here without a feature would hide a real
/// link failure, which is why the list is explicit rather than heuristic.
///
/// This table is one half of a two-sided contract: `crates/mps-core/cbindgen.toml`
/// (`after_includes`) emits the same names into `rigid_body.h`, so a C host that
/// reads the header knows which declarations it must not reference. Add or
/// remove a feature-gated export in both places — `xtask verify`'s `headers-cc`
/// step fails when the two disagree.
const FEATURE_GATED: &[(&str, &str)] = &[
    // `anvilkit-bridge` compiles the whole `anvilkit` module, including the
    // three `material_*` helpers that live in it.
    ("anvilkit_app_apply_aero_surfaces", "anvilkit-bridge"),
    ("anvilkit_app_apply_aero_voxel_grid", "anvilkit-bridge"),
    ("anvilkit_app_apply_fluid_aabb_forces", "anvilkit-bridge"),
    ("anvilkit_app_apply_trajectory_forces", "anvilkit-bridge"),
    ("anvilkit_app_constraint_to_joint", "anvilkit-bridge"),
    ("anvilkit_app_create", "anvilkit-bridge"),
    ("anvilkit_app_create_constraint", "anvilkit-bridge"),
    ("anvilkit_app_destroy", "anvilkit-bridge"),
    ("anvilkit_app_entity_to_body", "anvilkit-bridge"),
    ("anvilkit_app_entity_to_collider", "anvilkit-bridge"),
    ("anvilkit_app_entity_to_soft_body", "anvilkit-bridge"),
    ("anvilkit_app_remove_constraint", "anvilkit-bridge"),
    ("anvilkit_app_set_material", "anvilkit-bridge"),
    ("anvilkit_app_set_transform", "anvilkit-bridge"),
    ("anvilkit_app_spawn_body", "anvilkit-bridge"),
    ("anvilkit_app_spawn_body_with_collider", "anvilkit-bridge"),
    ("anvilkit_app_spawn_soft_body", "anvilkit-bridge"),
    ("anvilkit_app_sync_to_world", "anvilkit-bridge"),
    ("anvilkit_app_update", "anvilkit-bridge"),
    (
        "material_elastic_collision_relative_speed",
        "anvilkit-bridge",
    ),
    ("material_hertz_contact_force", "anvilkit-bridge"),
    ("material_stress_strain_linear", "anvilkit-bridge"),
    // `relative-force`: the `*_at_local_point` family and its accessors.
    ("rigid_body_add_force_at_local_point", "relative-force"),
    ("rigid_body_add_force_at_local_point_flag", "relative-force"),
    ("rigid_body_add_torque_at_local_point", "relative-force"),
    (
        "rigid_body_add_torque_at_local_point_flag",
        "relative-force",
    ),
    ("world_get_relative_force_enabled", "relative-force"),
    ("world_get_relative_force_local_point", "relative-force"),
    ("world_remove_relative_force", "relative-force"),
    ("world_set_relative_force_enabled", "relative-force"),
    ("world_set_relative_force_local_point", "relative-force"),
];

fn main() {
    println!("cargo:rerun-if-env-changed=CARGO_FEATURE_JNI");
    // The table is consumed only by `src/jni/abi_symbols.rs`. Without the `jni`
    // feature the shipped libraries are not linked into the test binary, so
    // the extern references could not resolve; skip the generation entirely.
    if std::env::var_os("CARGO_FEATURE_JNI").is_none() {
        return;
    }
    let manifest_dir = PathBuf::from(std::env::var("CARGO_MANIFEST_DIR").expect("manifest dir"));

    let mut declared = BTreeSet::new();
    for header in HEADERS {
        let path = manifest_dir.join(header);
        println!("cargo:rerun-if-changed={}", path.display());
        let text = std::fs::read_to_string(&path)
            .unwrap_or_else(|err| panic!("abi guard: cannot read {}: {err}", path.display()));
        for name in declared_functions(&strip_non_code(&text)) {
            declared.insert(name);
        }
    }

    let gated: BTreeSet<&str> = FEATURE_GATED.iter().map(|(name, _)| *name).collect();
    for name in &gated {
        assert!(
            declared.contains(*name),
            "abi guard: `{name}` is listed as feature-gated but no header declares it — \
             remove the stale allowlist entry"
        );
    }
    let linkable: Vec<&String> = declared
        .iter()
        .filter(|name| !gated.contains(name.as_str()))
        .collect();

    let mut out = String::new();
    out.push_str("// @generated by crates/mps-test/build.rs — do not edit.\n");
    out.push_str("//\n");
    out.push_str("// Every symbol the published headers declare, minus the feature-gated ones\n");
    out.push_str(
        "// listed in `GATED`. Referencing each one forces the linker to prove it exists.\n\n",
    );
    out.push_str("unsafe extern \"C\" {\n");
    for name in &linkable {
        let _ = writeln!(out, "    fn {name}();");
    }
    out.push_str("}\n\n");

    let _ = writeln!(
        out,
        "/// Number of header-declared symbols this build must link.\n\
         pub(crate) const LINKABLE_COUNT: usize = {};\n",
        linkable.len()
    );
    out.push_str("/// Symbols declared by the headers but compiled only under a feature.\n");
    out.push_str("pub(crate) const GATED: &[&str] = &[\n");
    for (name, feature) in FEATURE_GATED {
        let _ = writeln!(out, "    {name:?}, // {feature}");
    }
    out.push_str("];\n\n");

    out.push_str(
        "/// Addresses of every declared symbol. Merely taking them forces the link;\n\
         /// the test asserting on the table keeps the array from being dropped.\n\
         pub(crate) fn abi_symbol_addresses() -> Vec<usize> {\n    vec![\n",
    );
    for name in &linkable {
        let _ = writeln!(out, "        {name} as *const () as usize,");
    }
    out.push_str("    ]\n}\n");

    let out_dir = PathBuf::from(std::env::var("OUT_DIR").expect("OUT_DIR"));
    let dest = out_dir.join("abi_symbols.rs");
    std::fs::write(&dest, out)
        .unwrap_or_else(|err| panic!("abi guard: cannot write {}: {err}", dest.display()));
}

/// Drop comments and preprocessor lines so prose cannot look like a declaration.
///
/// Non-ASCII bytes are replaced by spaces rather than copied, so the output is
/// printable ASCII plus newlines: the parser only needs identifiers,
/// parentheses and punctuation.
fn strip_non_code(text: &str) -> String {
    let bytes = text.as_bytes();
    let mut out = String::with_capacity(bytes.len());
    let mut i = 0;
    let mut at_line_start = true;
    let mut in_line_comment = false;
    let mut in_block_comment = false;
    let mut in_string = false;

    while i < bytes.len() {
        let byte = bytes[i];
        if in_line_comment {
            if byte == b'\n' {
                in_line_comment = false;
                at_line_start = true;
                out.push('\n');
            }
            i += 1;
            continue;
        }
        if in_block_comment {
            if byte == b'*' && i + 1 < bytes.len() && bytes[i + 1] == b'/' {
                in_block_comment = false;
                i += 2;
                continue;
            }
            if byte == b'\n' {
                at_line_start = true;
                out.push('\n');
            }
            i += 1;
            continue;
        }
        if in_string {
            if byte == b'"' {
                in_string = false;
            }
            out.push(' ');
            i += 1;
            continue;
        }
        match byte {
            b'/' if i + 1 < bytes.len() && bytes[i + 1] == b'/' => {
                in_line_comment = true;
                i += 2;
                continue;
            }
            b'/' if i + 1 < bytes.len() && bytes[i + 1] == b'*' => {
                in_block_comment = true;
                i += 2;
                continue;
            }
            b'"' => {
                in_string = true;
                out.push(' ');
                i += 1;
                continue;
            }
            b'#' if at_line_start => {
                // A preprocessor line: skip to the newline, then resume clean.
                while i < bytes.len() && bytes[i] != b'\n' {
                    i += 1;
                }
                at_line_start = true;
                out.push('\n');
                continue;
            }
            b'\n' => {
                at_line_start = true;
                out.push('\n');
                i += 1;
                continue;
            }
            _ => {}
        }
        if byte.is_ascii_whitespace() {
            out.push(' ');
        } else if byte.is_ascii() {
            at_line_start = false;
            out.push(byte as char);
        } else {
            out.push(' ');
        }
        i += 1;
    }

    out
}

/// Every `name(...)` declaration in a stripped cbindgen header, in source order.
///
/// The rule is deliberately narrow so that struct members, typedefs and
/// function-pointer fields cannot be mistaken for entry points: the identifier
/// must touch the `(` directly, the parenthesised list must be balanced, and
/// the statement must end with `);`. That is exactly how cbindgen emits a
/// function, and it parses the real headers down to the expected 1015 / 104
/// counts (the companion test asserts the counts did not collapse).
fn declared_functions(text: &str) -> Vec<String> {
    let bytes = text.as_bytes();
    let mut names = Vec::new();

    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] != b'(' || i == 0 {
            i += 1;
            continue;
        }
        // The identifier must touch the parenthesis: `name(` — no space.
        if !is_ident_byte(bytes[i - 1]) {
            i += 1;
            continue;
        }
        let mut start = i - 1;
        while start > 0 && is_ident_byte(bytes[start - 1]) {
            start -= 1;
        }
        // A declaration's name follows a return type — often `Type *` — never
        // a `,` or `.`. A function-pointer member looks like `(*cb)(...)`,
        // where the parenthesis does not touch an identifier at all, so it is
        // rejected by the check above.
        if start == 0 || matches!(bytes[start - 1], b'(' | b',' | b'.') {
            i += 1;
            continue;
        }

        // Walk to the balanced `)`, rejecting a body or a second statement.
        let mut depth = 1usize;
        let mut j = i + 1;
        let mut abandoned = false;
        while j < bytes.len() {
            match bytes[j] {
                b'(' => depth += 1,
                b')' => {
                    depth -= 1;
                    if depth == 0 {
                        break;
                    }
                }
                b';' | b'{' | b'}' => {
                    abandoned = true;
                    break;
                }
                _ => {}
            }
            j += 1;
        }
        if abandoned || depth != 0 || j >= bytes.len() {
            i += 1;
            continue;
        }

        // `);` may be separated by whitespace only.
        let mut k = j + 1;
        while k < bytes.len() && bytes[k].is_ascii_whitespace() {
            k += 1;
        }
        if k < bytes.len() && bytes[k] == b';' {
            names.push(text[start..i].to_string());
            i = k;
            continue;
        }
        i += 1;
    }

    names
}

fn is_ident_byte(byte: u8) -> bool {
    byte.is_ascii_alphanumeric() || byte == b'_'
}
