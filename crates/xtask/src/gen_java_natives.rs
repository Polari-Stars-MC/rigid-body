//! `gen-java-natives` subcommand: derive the **canonical** Java `native`
//! declaration list from the Rust JNI macro invocations.
//!
//! # Why this exists
//!
//! Every JNI entry point of `mps-jni` is declared by one of three
//! `macro_rules!` macros (`jni!`, `jni_e_c`, `jni_space!`) in the regular shape
//!
//! ```text
//! macro!(ret_kind name(arg_kind arg_name, ...) { body })
//! ```
//!
//! and each macro exports the symbol `Java_org_polaris2023_mps_MPSNative_<name>`
//! through `export_name = concat!(...)`. The seven `MPSNative.java` declaration
//! files under `crates/mps-test/java/<scenario>/` declare the same methods as
//! `public static native` and are hand-maintained; the program half of each
//! scenario lives next to them in `MPSTest.java`. A rename or a parameter change
//! in Rust could silently leave a declaration behind, so this module turns the
//! macro invocations into one canonical list that a mirror test can compare the
//! declarations against.
//!
//! # The kind → Java type mapping
//!
//! The `@ty` arms of `jni!` in `crates/mps-jni/src/macros.rs` are the single
//! source of truth for what a kind means on the Rust side; this module parses
//! that table instead of keeping a second copy of it, then maps the resulting
//! Rust type to its Java spelling. Two arms (`@ty env`, `@ty class`) belong to
//! `jni_e_c` and describe the `JNIEnv`/`jclass` the macro injects — they are not
//! Java parameters and are skipped by name.
//!
//! # Sharing the parser with the mirror test
//!
//! `crates/xtask` is a binary-only crate, so `mps-test` cannot depend on it. The
//! mirror test therefore pulls this file in with a `#[path]` module declaration
//! (`crates/mps-test/src/jni/jni_signature_consistency.rs`) instead of keeping a
//! second copy of the scanner: the test and `cargo run -p xtask -- gen-java-
//! natives` run the *same* code. That is why everything here is `std`-only and
//! takes the directory it scans as an argument instead of finding it itself.

use std::fmt;
use std::fs;
use std::path::{Path, PathBuf};

/// The macros that declare exactly one JNI entry point.
const DECLARING_MACROS: &[&str] = &["jni", "jni_e_c", "jni_space"];

/// Macro arguments that exist only on the Rust side: `jni_e_c` prepends them to
/// every entry point so the body can reach the JVM. They are not Java
/// parameters and never appear in a fixture.
const INJECTED_ARGS: &[&str] = &["env", "class"];

/// The only hand-written JNI export ledger.
///
/// Each entry carries both sides of the contract: the Java declaration and the
/// exact Rust function-pointer type. The declaration scanner and the link/type
/// guard expand this same list, so a fifth literal export must be registered
/// here before the canonical scan can pass.
macro_rules! for_each_hand_written_export {
    ($callback:ident) => {
        $callback! {
            {
                function: abiLastErrorMessage,
                symbol: "Java_org_polaris2023_mps_MPSNative_abiLastErrorMessage",
                owner: MpsNative,
                name: "abiLastErrorMessage",
                ret: "String",
                args: [],
                rust_type: for<'env> extern "system" fn(
                    ljni::JNIEnv<'env>,
                    ljni::sys::jclass,
                ) -> ljni::sys::jstring
            },
            {
                function: RustMemoryFree,
                symbol: "Java_org_polaris2023_mps_collision_rapier_RapierConnect_RustMemoryFree",
                owner: RapierConnect,
                name: "RustMemoryFree",
                ret: "void",
                args: [("long", "_handle")],
                rust_type: for<'env> extern "system" fn(
                    ljni::JNIEnv<'env>,
                    ljni::sys::jclass,
                    ljni::sys::jlong,
                ) -> ()
            },
            {
                function: worldGetArenaDirectByteBuffer,
                symbol: "Java_org_polaris2023_mps_MPSNative_worldGetArenaDirectByteBuffer",
                owner: MpsNative,
                name: "worldGetArenaDirectByteBuffer",
                ret: "java.nio.ByteBuffer",
                args: [("long", "world")],
                rust_type: for<'env> extern "system" fn(
                    ljni::JNIEnv<'env>,
                    ljni::sys::jclass,
                    ljni::sys::jlong,
                ) -> ljni::sys::jobject
            },
            {
                function: cosmosWorldGetArenaDirectByteBuffer,
                symbol: "Java_org_polaris2023_mps_MPSNative_cosmosWorldGetArenaDirectByteBuffer",
                owner: MpsNative,
                name: "cosmosWorldGetArenaDirectByteBuffer",
                ret: "java.nio.ByteBuffer",
                args: [("long", "world")],
                rust_type: for<'env> extern "system" fn(
                    ljni::JNIEnv<'env>,
                    ljni::sys::jclass,
                    ljni::sys::jlong,
                ) -> ljni::sys::jobject
            },
        }
    };
}

// The mirror invokes this re-export through its included module; xtask itself
// invokes the locally defined macro directly.
#[allow(unused_imports)]
pub(crate) use for_each_hand_written_export;

/// The Java class that owns a native declaration.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum JavaOwner {
    MpsNative,
    RapierConnect,
}

impl JavaOwner {
    fn binary_name(self) -> &'static str {
        match self {
            Self::MpsNative => "org.polaris2023.mps.MPSNative",
            Self::RapierConnect => "org.polaris2023.mps.collision.rapier.RapierConnect",
        }
    }

    fn output_name(self) -> &'static str {
        match self {
            Self::MpsNative => "MPSNative.natives.java",
            Self::RapierConnect => "RapierConnect.natives.java",
        }
    }
}

/// One parsed `public static native` declaration, in Java spelling.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NativeDecl {
    /// Java class whose `native` method resolves to the export.
    pub owner: JavaOwner,
    /// Java return type, e.g. `long`, `void`, `double[]`.
    pub ret: String,
    /// Method name, i.e. the exported `Java_..._MPSNative_<name>` suffix.
    pub name: String,
    /// `(java type, parameter name)` in declaration order.
    pub args: Vec<(String, String)>,
}

impl NativeDecl {
    /// The signature without the parameter names, e.g.
    /// `worldStep(long,double) -> void`. This is what a drift report quotes.
    pub fn signature(&self) -> String {
        let args = self
            .args
            .iter()
            .map(|(ty, _)| ty.as_str())
            .collect::<Vec<_>>()
            .join(",");
        format!("{}({}) -> {}", self.name, args, self.ret)
    }

    /// The Java declaration line, parameter names included.
    pub fn java_line(&self) -> String {
        let args = self
            .args
            .iter()
            .map(|(ty, name)| format!("{ty} {name}"))
            .collect::<Vec<_>>()
            .join(", ");
        format!(
            "    public static native {} {}({});",
            self.ret, self.name, args
        )
    }
}

macro_rules! native_declarations_from_ledger {
    ($( {
        function: $function:ident,
        symbol: $symbol:literal,
        owner: $owner:ident,
        name: $name:literal,
        ret: $ret:literal,
        args: [$(($java_ty:literal, $arg_name:literal)),* $(,)?],
        rust_type: $rust_type:ty
    } ),* $(,)?) => {
        vec![$(
            NativeDecl {
                owner: JavaOwner::$owner,
                ret: $ret.to_string(),
                name: $name.to_string(),
                args: vec![$(($java_ty.to_string(), $arg_name.to_string())),*],
            }
        ),*]
    };
}

/// Declarations carried by the hand-written export ledger.
///
/// Only a real [`scan`] appends these to its result. Keeping the expansion
/// available to the mirror lets it check every ledger entry without repeating
/// the four declarations in a test-side table.
#[doc(hidden)]
pub fn hand_written_declarations() -> Vec<NativeDecl> {
    for_each_hand_written_export!(native_declarations_from_ledger)
}

macro_rules! symbols_from_ledger {
    ($( {
        function: $function:ident,
        symbol: $symbol:literal,
        owner: $owner:ident,
        name: $name:literal,
        ret: $ret:literal,
        args: [$($args:tt)*],
        rust_type: $rust_type:ty
    } ),* $(,)?) => {
        vec![$($symbol),*]
    };
}

fn hand_written_symbols() -> Vec<&'static str> {
    for_each_hand_written_export!(symbols_from_ledger)
}

/// A macro invocation the scanner could not turn into a [`NativeDecl`], or a
/// literal JNI export missing from the hand-written ledger. Listed, never
/// skipped silently.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Unparsed {
    /// `<file>:<line>` of the invocation.
    pub location: String,
    /// The method name when the head was readable, otherwise the macro name.
    pub name: String,
    /// Why the invocation was rejected.
    pub reason: String,
}

impl fmt::Display for Unparsed {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}: {} ({})", self.location, self.name, self.reason)
    }
}

/// The result of one scan.
#[derive(Debug, Clone, Default)]
pub struct Scan {
    /// Declarations in source order (file name, then offset).
    pub declarations: Vec<NativeDecl>,
    /// Invocations that looked like declarations but did not parse.
    pub unparsed: Vec<Unparsed>,
    /// Files the scan read.
    pub files: usize,
}

impl Scan {
    /// The declarations sorted by name, which is the canonical file's order.
    pub fn sorted(&self) -> Vec<&NativeDecl> {
        let mut out: Vec<&NativeDecl> = self.declarations.iter().collect();
        out.sort_by(|a, b| a.name.cmp(&b.name));
        out
    }

    /// Java owner/name pairs declared more than once across the whole crate.
    ///
    /// JNI's short export name includes the Java class, so equal method names
    /// on different owners are legal. Equal names on one owner are not.
    pub fn duplicate_names(&self) -> Vec<(JavaOwner, String)> {
        let mut names: Vec<(JavaOwner, &str)> = self
            .declarations
            .iter()
            .map(|declaration| (declaration.owner, declaration.name.as_str()))
            .collect();
        names.sort_unstable();
        let mut duplicates = Vec::new();
        for window in names.windows(2) {
            if window[0] == window[1]
                && duplicates
                    .last()
                    .map(|(owner, name): &(JavaOwner, String)| (*owner, name.as_str()))
                    != Some(window[0])
            {
                duplicates.push((window[0].0, window[0].1.to_string()));
            }
        }
        duplicates
    }
}

/// Read every `.rs` file under `dir` (recursively) and parse the declarations in
/// it. `dir` is `crates/mps-jni/src`.
pub fn scan(dir: &Path) -> Scan {
    let mut paths = Vec::new();
    collect_rs_files(dir, &mut paths);
    paths.sort();

    let sources = paths
        .iter()
        .filter_map(|path| {
            let text = fs::read_to_string(path).ok()?;
            let file = path
                .file_name()
                .and_then(|name| name.to_str())
                .unwrap_or("<unknown>")
                .to_string();
            Some((file, text))
        })
        .collect::<Vec<_>>();
    scan_sources(&sources, true)
}

/// Scan one in-memory source string without appending the hand-written ledger.
/// This keeps negative parser tests small and prevents four unrelated entries
/// from changing their declaration counts or duplicate-name assertions.
///
/// Literal `export_name` attributes are still checked against the ledger: an
/// unregistered hand-written JNI export must not become invisible just because
/// the input came from memory rather than the production directory.
#[doc(hidden)]
#[allow(dead_code)] // Consumed only by the including mps-test mirror.
pub fn scan_text(source: &str) -> Scan {
    scan_sources(&[("<memory>".to_string(), source.to_string())], false)
}

fn scan_sources(sources: &[(String, String)], include_hand_written: bool) -> Scan {
    let mut scan = Scan {
        files: sources.len(),
        ..Scan::default()
    };

    // The `@ty` table first: a declaration can only be classified against it.
    let mut kinds = Vec::new();
    for (_, source) in sources {
        parse_ty_table(source, &mut kinds);
    }

    let hand_written_symbols = hand_written_symbols();
    for (file, source) in sources {
        scan_source(file, source, &kinds, &mut scan);
        scan_literal_exports(file, source, &hand_written_symbols, &mut scan);
    }
    if include_hand_written {
        scan.declarations.extend(hand_written_declarations());
    }
    scan
}

/// The canonical Java source for one owner: one line per declaration, sorted
/// by name, ready to be diffed against a fixture's declaration block.
pub fn canonical_source_for(scan: &Scan, owner: JavaOwner) -> String {
    let declarations = scan
        .sorted()
        .into_iter()
        .filter(|declaration| declaration.owner == owner)
        .collect::<Vec<_>>();
    let mut out = String::new();
    out.push_str(&format!(
        "// Canonical JNI native declarations for {}.\n\
         // Generated by `cargo run -p xtask -- gen-java-natives` from the\n\
         // `jni!` / `jni_e_c` / `jni_space!` invocations and the hand-written\n\
         // export ledger in crates/xtask/src/gen_java_natives.rs.\n\
         // Do not edit by hand: the Rust declarations are the source of truth.\n",
        owner.binary_name()
    ));
    out.push_str(&format!(
        "// {} declarations, sorted by method name.\n\n",
        declarations.len()
    ));
    for declaration in declarations {
        out.push_str(&declaration.java_line());
        out.push('\n');
    }
    out
}

/// The canonical `MPSNative` declaration source.
pub fn canonical_source(scan: &Scan) -> String {
    canonical_source_for(scan, JavaOwner::MpsNative)
}

/// Write the canonical file and report the count. `out_dir` defaults to
/// `<workspace>/target/javagen`.
pub fn run(workspace_root: &Path, out_dir: Option<&str>) -> Result<String, String> {
    let jni_src = workspace_root.join("crates/mps-jni/src");
    if !jni_src.is_dir() {
        return Err(format!("{} is not a directory", jni_src.display()));
    }
    let scan = scan(&jni_src);

    let out_dir = match out_dir {
        Some(dir) => PathBuf::from(dir),
        None => workspace_root.join("target/javagen"),
    };
    fs::create_dir_all(&out_dir).map_err(|e| format!("create {}: {e}", out_dir.display()))?;
    let mut out_paths = Vec::new();
    for owner in [JavaOwner::MpsNative, JavaOwner::RapierConnect] {
        let out_path = out_dir.join(owner.output_name());
        let canonical = match owner {
            JavaOwner::MpsNative => canonical_source(&scan),
            JavaOwner::RapierConnect => canonical_source_for(&scan, owner),
        };
        fs::write(&out_path, canonical)
            .map_err(|e| format!("write {}: {e}", out_path.display()))?;
        out_paths.push(out_path);
    }

    let duplicates = scan.duplicate_names();
    let mut report = format!(
        "xtask gen-java-natives: {} declarations from {} macro invocations and hand-written exports in {} files\n  \
         canonical lists: {}\n  unparsed invocations and unregistered exports: {}",
        scan.declarations.len(),
        scan.declarations.len() + scan.unparsed.len(),
        scan.files,
        out_paths
            .iter()
            .map(|path| path.display().to_string())
            .collect::<Vec<_>>()
            .join(", "),
        scan.unparsed.len(),
    );
    if !duplicates.is_empty() {
        let mut lines = String::new();
        for (owner, name) in &duplicates {
            let signatures = scan
                .declarations
                .iter()
                .filter(|declaration| declaration.owner == *owner && &declaration.name == name)
                .map(NativeDecl::signature)
                .collect::<Vec<_>>()
                .join(" | ");
            lines.push_str(&format!("\n  - {}: {signatures}", owner.binary_name()));
        }
        report.push_str(&format!("\nduplicate declarations:{lines}"));
    }
    if !scan.unparsed.is_empty() {
        let mut lines = String::new();
        for entry in &scan.unparsed {
            lines.push_str(&format!("\n  - {entry}"));
        }
        return Err(format!(
            "{report}\ncannot derive a Java signature for:{lines}"
        ));
    }
    Ok(report)
}

fn collect_rs_files(dir: &Path, out: &mut Vec<PathBuf>) {
    let Ok(entries) = fs::read_dir(dir) else {
        return;
    };
    for entry in entries.flatten() {
        let path = entry.path();
        if path.is_dir() {
            collect_rs_files(&path, out);
        } else if path.extension().and_then(|e| e.to_str()) == Some("rs") {
            out.push(path);
        }
    }
}

/// Parse the `(@ty <kind>) => { <rust type> };` arms of `jni!`.
///
/// The delegating arms of `jni_e_c` and `jni_space!` (`(@ty $kind:ident) => {
/// jni!(@ty $kind) };`) are skipped: their kind is a metavariable, not a name.
fn parse_ty_table(source: &str, out: &mut Vec<(String, String)>) {
    for line in source.lines() {
        let trimmed = line.trim();
        let Some(rest) = trimmed.strip_prefix("(@ty ") else {
            continue;
        };
        let Some((kind, tail)) = rest.split_once(") => {") else {
            continue;
        };
        let Some((rust, _)) = tail.split_once('}') else {
            continue;
        };
        let kind = kind.trim();
        let rust = rust.trim();
        if kind.contains('$') || rust.contains('!') || kind.is_empty() || rust.is_empty() {
            continue;
        }
        if !out.iter().any(|(known, _)| known == kind) {
            out.push((kind.to_string(), rust.to_string()));
        }
    }
}

/// The Java spelling of a Rust JNI type.
///
/// `boolean` is a `jbyte` on the wire (see `@ty boolean` in `macros.rs`) but a
/// Java `boolean` in the fixture, which is the convention the whole surface
/// already follows; there is no plain `byte` kind that could collide with it.
///
/// A reference handle (`JObject<'_>`, or any other lifetime) is `Object`: every
/// Java reference type is assignable to it, so `Object listener` is what a
/// fixture declares. The simple name matches how `jstring` is spelled `String`
/// here - qualifying it as `java.lang.Object` would make the generated list
/// longer than the fixture it is diffed against without adding information.
fn rust_to_java(rust: &str) -> Option<&'static str> {
    if rust.starts_with("JObject<") {
        return Some("Object");
    }
    Some(match rust {
        "jlong" => "long",
        "jint" => "int",
        "jdouble" => "double",
        "jbyte" => "boolean",
        "jstring" => "String",
        "jbyteArray" => "byte[]",
        "jbooleanArray" => "boolean[]",
        "jdoubleArray" => "double[]",
        "jlongArray" => "long[]",
        "()" => "void",
        _ => return None,
    })
}

/// Resolve a macro kind (`long`, `boolean`, `double_array`, ...) to its Java
/// spelling through the `@ty` table.
fn kind_to_java(kind: &str, kinds: &[(String, String)]) -> Result<String, String> {
    let Some((_, rust)) = kinds.iter().find(|(known, _)| known == kind) else {
        return Err(format!("kind `{kind}` has no `@ty` arm in macros.rs"));
    };
    match rust_to_java(rust) {
        Some(java) => Ok(java.to_string()),
        None => Err(format!(
            "kind `{kind}` maps to Rust type `{rust}`, which has no Java spelling"
        )),
    }
}

fn is_ident_byte(byte: u8) -> bool {
    byte.is_ascii_alphanumeric() || byte == b'_'
}

fn line_of(source: &str, offset: usize) -> usize {
    source[..offset.min(source.len())].matches('\n').count() + 1
}

/// Find the matching `)` for the `(` at `open`, ignoring comments, strings and
/// character literals. Lifetimes (`'_`, `'a`) are not mistaken for char
/// literals: a `'` only opens one when it closes immediately or starts an
/// escape.
fn matching_paren(source: &[u8], open: usize) -> Option<usize> {
    let mut depth = 0usize;
    let mut i = open;
    let mut line_comment = false;
    let mut block_comment = false;
    let mut string = false;
    let mut char_literal = false;
    while i < source.len() {
        let byte = source[i];
        if line_comment {
            if byte == b'\n' {
                line_comment = false;
            }
            i += 1;
            continue;
        }
        if block_comment {
            if byte == b'*' && source.get(i + 1) == Some(&b'/') {
                block_comment = false;
                i += 2;
            } else {
                i += 1;
            }
            continue;
        }
        if string || char_literal {
            if byte == b'\\' {
                i += 2;
                continue;
            }
            if (string && byte == b'"') || (char_literal && byte == b'\'') {
                string = false;
                char_literal = false;
            }
            i += 1;
            continue;
        }
        match byte {
            b'/' if source.get(i + 1) == Some(&b'/') => {
                line_comment = true;
                i += 2;
            }
            b'/' if source.get(i + 1) == Some(&b'*') => {
                block_comment = true;
                i += 2;
            }
            b'"' => {
                string = true;
                i += 1;
            }
            b'\'' => {
                // `'a'` / `'\n'` are char literals; `'a` alone is a lifetime.
                let escaped = source.get(i + 1) == Some(&b'\\');
                let closes = source.get(i + 2) == Some(&b'\'');
                char_literal = escaped || closes;
                i += 1;
            }
            b'(' => {
                depth += 1;
                i += 1;
            }
            b')' => {
                depth -= 1;
                if depth == 0 {
                    return Some(i);
                }
                i += 1;
            }
            _ => i += 1,
        }
    }
    None
}

/// Read one identifier starting at `at`, returning it and the index after it.
fn take_ident(source: &str, at: usize) -> Option<(&str, usize)> {
    let bytes = source.as_bytes();
    let mut end = at;
    while end < bytes.len() && is_ident_byte(bytes[end]) {
        end += 1;
    }
    if end == at {
        return None;
    }
    Some((&source[at..end], end))
}

fn skip_ws(source: &str, at: usize) -> usize {
    let bytes = source.as_bytes();
    let mut i = at;
    while i < bytes.len() && bytes[i].is_ascii_whitespace() {
        i += 1;
    }
    i
}

/// Parse every declaring-macro invocation in one file.
fn scan_source(file: &str, source: &str, kinds: &[(String, String)], scan: &mut Scan) {
    let bytes = source.as_bytes();
    for macro_name in DECLARING_MACROS {
        let mut from = 0usize;
        while let Some(relative) = source[from..].find(macro_name) {
            let at = from + relative;
            from = at + macro_name.len();
            // A whole identifier, not the tail of a longer one.
            if at > 0 && is_ident_byte(bytes[at - 1]) {
                continue;
            }
            let bang = skip_ws(source, from);
            if bytes.get(bang) != Some(&b'!') {
                continue;
            }
            let open = skip_ws(source, bang + 1);
            if bytes.get(open) != Some(&b'(') {
                continue;
            }
            let location = format!("{file}:{}", line_of(source, at));
            let Some(close) = matching_paren(bytes, open) else {
                scan.unparsed.push(Unparsed {
                    location,
                    name: (*macro_name).to_string(),
                    reason: "unbalanced invocation".to_string(),
                });
                continue;
            };
            let invocation = &source[open + 1..close];
            // `@ty` / `@default` arms are macro plumbing, not declarations, and
            // the macro *definitions* live in the same tree.
            if invocation.trim_start().starts_with('@') {
                continue;
            }
            match parse_invocation(invocation, kinds) {
                Ok(declaration) => scan.declarations.push(declaration),
                Err(reason) => scan.unparsed.push(Unparsed {
                    location,
                    name: method_name_hint(invocation),
                    reason,
                }),
            }
        }
    }
}

/// Check literal `#[unsafe(export_name = "Java_...")]` attributes against the
/// same ledger that supplies their canonical declarations and link assertions.
/// Macro-generated `export_name = concat!(...)` attributes are deliberately not
/// literal exports and remain the responsibility of the macro parser above.
fn scan_literal_exports(file: &str, source: &str, registered: &[&'static str], scan: &mut Scan) {
    const ATTRIBUTE: &str = "#[unsafe";

    let mut from = 0usize;
    while let Some(relative) = source[from..].find(ATTRIBUTE) {
        let at = from + relative;
        from = at + ATTRIBUTE.len();
        let open = skip_ws(source, from);
        if source.as_bytes().get(open) != Some(&b'(') {
            continue;
        }
        let Some(close) = matching_paren(source.as_bytes(), open) else {
            continue;
        };
        let Some(symbol) = literal_export_name(&source[open + 1..close]) else {
            continue;
        };
        if !registered.contains(&symbol) {
            scan.unparsed.push(Unparsed {
                location: format!("{file}:{}", line_of(source, at)),
                name: symbol.to_string(),
                reason: "literal JNI export is not registered in \
                          for_each_hand_written_export"
                    .to_string(),
            });
        }
        from = close + 1;
    }
}

/// Extract the symbol from the inside of one `unsafe(...)` attribute. A
/// non-literal value, including the macros' `concat!(...)`, returns `None`.
fn literal_export_name(attribute: &str) -> Option<&str> {
    let rest = attribute.trim_start().strip_prefix("export_name")?;
    let rest = rest.trim_start().strip_prefix('=')?.trim_start();
    let rest = rest.strip_prefix('"')?;
    let close = rest.find('"')?;
    if !rest[close + 1..].trim().is_empty() {
        return None;
    }
    Some(&rest[..close])
}

/// Best-effort name for an invocation that failed to parse, so the report names
/// the method instead of only a line number.
fn method_name_hint(invocation: &str) -> String {
    let trimmed = invocation.trim_start();
    let mut fields = trimmed.split_whitespace();
    let _ret = fields.next();
    fields
        .next()
        .map(|name| name.trim_end_matches('(').to_string())
        .unwrap_or_else(|| "<unreadable head>".to_string())
}

/// Parse the inside of `macro!( ... )`:
/// `ret_kind name(arg_kind arg_name, ...) { body }`.
fn parse_invocation(invocation: &str, kinds: &[(String, String)]) -> Result<NativeDecl, String> {
    let start = skip_ws(invocation, 0);
    let (ret_kind, after_ret) =
        take_ident(invocation, start).ok_or_else(|| "expected a return kind".to_string())?;
    let name_at = skip_ws(invocation, after_ret);
    let (name, after_name) = take_ident(invocation, name_at)
        .ok_or_else(|| "expected a method name after the return kind".to_string())?;
    let open = skip_ws(invocation, after_name);
    if invocation.as_bytes().get(open) != Some(&b'(') {
        return Err(format!("expected `(` after `{name}`"));
    }
    let close = matching_paren(invocation.as_bytes(), open)
        .ok_or_else(|| format!("unbalanced parameter list of `{name}`"))?;
    let after_args = skip_ws(invocation, close + 1);
    if invocation.as_bytes().get(after_args) != Some(&b'{') {
        return Err(format!(
            "`{name}` does not follow the `ret name(args) {{ body }}` shape"
        ));
    }

    let ret = kind_to_java(ret_kind, kinds)?;
    let mut args = Vec::new();
    for part in invocation[open + 1..close].split(',') {
        let part = part.trim();
        if part.is_empty() {
            continue;
        }
        let fields = part.split_whitespace().collect::<Vec<_>>();
        if fields.len() != 2 {
            return Err(format!("`{name}`: parameter `{part}` is not `kind name`"));
        }
        let (kind, arg_name) = (fields[0], fields[1]);
        if INJECTED_ARGS.contains(&kind) {
            continue;
        }
        args.push((kind_to_java(kind, kinds)?, arg_name.to_string()));
    }
    Ok(NativeDecl {
        owner: JavaOwner::MpsNative,
        ret,
        name: name.to_string(),
        args,
    })
}
