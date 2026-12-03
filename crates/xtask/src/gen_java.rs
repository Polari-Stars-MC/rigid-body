//! `gen-java` subcommand: scans `#[java_struct]` / `#[java_enum]`, generates
//! Java value classes (POJOs) from the `#[repr(C)]` layout.
//!
//! The package name lives in the attribute:
//! `#[java_struct(package = "org.polaris2023.mps.ffi")]`; the default is
//! `org.polaris2023.mps.ffi`. Generated files land in
//! `<output>/<package path>/<Name>.java` and carry the matching `package`
//! line. Without an explicit output directory everything is written to
//! `<workspace>/target/javagen` (created on demand).
//!
//! Every generated Java class:
//! - holds a `NativeMemory mem` plus a `long offset`;
//! - exposes one getter/setter per field (through `NativeMemory`'s
//!   `getDouble`/`getLong`/`getInt`/`getBool`/`putXxx`, never `sun.misc.Unsafe`
//!   directly);
//! - reports the C layout size through `sizeOf()`;
//! - `java_enum` yields a set of `public static final int` constants plus
//!   `fromRaw`/`toRaw`.
//!
//! # Two passes, and why
//!
//! `#[repr(C)]` layout is a whole-workspace property: struct `B` may name a
//! struct `A` that is declared later in the scan order (a *forward
//! reference*). The generator used to classify each field with only the types
//! discovered so far, and fell back to "8 bytes, align 8" for anything it did
//! not know. A forward reference therefore silently computed `sizeof(A) = 8`
//! instead of its real size and every following offset in `B` — and in every
//! struct that embeds `B` — was wrong, without a single diagnostic.
//!
//! The generator now runs two passes:
//!
//! 1. [`TypeRegistry::collect_dir`] records **every** annotated struct/enum
//!    name in the workspace plus every `pub type X = Y;` alias. This pass only
//!    looks at names, so scan order stops mattering.
//! 2. [`TypeRegistry::finalize_layout`] classifies each field against those
//!    complete name sets (an unknown type is an `Err`, never a guess) and then
//!    solves the size/align of every struct, recursing through nested structs
//!    and rejecting by-value cycles.
//!
//! Only after both passes are the offsets handed to the Java code generator.
//!
//! Layout rules (identical to the C ABI that `rigid_body.h` declares):
//! - `f64` → 8B/align 8, `f32` → 4B/align 4
//! - `u32`/`i32`/`enum` → 4B/align 4, `u64`/`i64`/`usize`/`isize` → 8B/align 8
//! - `Bool` (`#[repr(C)] struct Bool(u8)`) → 1B/align 1
//! - nested struct → its own size/align (solved recursively)
//! - `[T; N]` → `N * sizeof(T)`, align = align(T)
//! - field offsets are rounded up to the field's alignment, the struct's
//!   alignment is `max(field alignments, #[repr(align(N))])`, and the struct's
//!   size is rounded up to that alignment.

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

use quote::ToTokens;
use syn::{Item, ItemEnum, ItemStruct, Visibility};

use crate::JAVA_PACKAGE_DEFAULT;

/// One field of an annotated struct, with its resolved C offset/size.
#[derive(Debug, Clone)]
pub struct FieldInfo {
    pub rust_name: String,
    pub java_name: String,
    pub rust_type: String,
    pub java_type: String,
    pub offset: u64,
    pub size: u64,
    pub kind: FieldKind,
    pub skip: bool,
}

/// Resolved type of one field. `Struct`/`Enum` carry the *resolved* Rust
/// name (aliases are already followed by [`classify_type`]).
#[derive(Debug, Clone, PartialEq)]
pub enum FieldKind {
    Double,
    Float,
    /// `i8`/`u8` — 1 byte, align 1. Signedness only affects the Java
    /// accessor's sign extension, which `getByte` already provides.
    Byte,
    /// `i16`/`u16` — 2 bytes, align 2.
    Short,
    U32,
    I32,
    U64,
    I64,
    Bool,
    Struct(String),
    Enum(String),
    Array(Box<FieldKind>, usize),
}

/// A fully laid out annotated struct.
#[derive(Debug, Clone)]
pub struct StructInfo {
    pub name: String,
    pub java_name: String,
    pub fields: Vec<FieldInfo>,
    pub size: u64,
    pub align: u64,
    pub package: String,
}

/// A fully parsed annotated enum. `#[repr(C)]` enums are `int`-sized in the
/// C ABI, so no size solving is needed.
#[derive(Debug, Clone)]
pub struct EnumInfo {
    pub name: String,
    pub java_name: String,
    pub variants: Vec<(String, i64)>,
    pub package: String,
}

/// One field as written in Rust, before any type resolution.
#[derive(Debug, Clone)]
pub struct RawField {
    pub rust_name: String,
    pub rust_type: String,
    /// `#[java_field(name = "...")]`, if present.
    pub java_name: Option<String>,
    pub skip: bool,
}

/// An annotated struct before layout: only names and raw field spellings.
#[derive(Debug, Clone)]
pub struct RawStruct {
    pub name: String,
    pub java_name: String,
    pub package: String,
    pub fields: Vec<RawField>,
    /// `#[repr(align(N))]`, if the type declares one.
    pub explicit_align: Option<u64>,
}

/// Pass 1 result: every annotated type and alias name in the workspace.
#[derive(Debug, Default, Clone)]
pub struct TypeRegistry {
    /// Raw structs keyed by Rust name.
    pub structs: BTreeMap<String, RawStruct>,
    /// Parsed enums keyed by Rust name.
    pub enums: BTreeMap<String, EnumInfo>,
    /// `pub type X = Y;` → `Y` (unresolved; chains are followed on use).
    pub aliases: BTreeMap<String, String>,
}

impl TypeRegistry {
    /// Record every annotated item and alias declared in one parsed file.
    pub fn collect_source(&mut self, file: &syn::File) -> Result<(), String> {
        for item in &file.items {
            match item {
                Item::Struct(s)
                    if has_attr(&s.attrs, "java_struct")
                        && is_repr_c(&s.attrs)
                        && is_pub(&s.vis) =>
                {
                    let raw = parse_struct(s)?;
                    self.structs.insert(raw.name.clone(), raw);
                }
                Item::Enum(e)
                    if has_attr(&e.attrs, "java_enum") && is_repr_c(&e.attrs) && is_pub(&e.vis) =>
                {
                    let info = parse_enum(e)?;
                    self.enums.insert(info.name.clone(), info);
                }
                // `pub type RigidBodyHandleRaw = u64;` — a field may name the
                // alias instead of the primitive, and the alias must still be
                // laid out as the primitive it denotes.
                Item::Type(t) if is_pub(&t.vis) => {
                    if let syn::Type::Path(path) = &*t.ty
                        && let Some(last) = path.path.segments.last()
                    {
                        let target = last.ident.to_string();
                        self.aliases.insert(t.ident.to_string(), target);
                    }
                }
                _ => {}
            }
        }
        Ok(())
    }

    /// Walk `dir` and collect every `.rs` file that can contribute a type.
    ///
    /// Files are filtered on their **raw bytes** first: a source file that
    /// mentions none of `#[java_struct]`, `#[java_enum]` or `pub type` cannot
    /// declare a generated type, a generated type's fields, or an alias, so it
    /// is skipped without being decoded.
    ///
    /// A file that does mention one of them but cannot be decoded or parsed is
    /// an error when it carries an annotation (the set of generated types
    /// would be incomplete), and is returned in the skip list otherwise: a
    /// missing alias surfaces later as an `unknown field type` error naming
    /// the alias, which is loud enough to fix without guessing here.
    pub fn collect_dir(&mut self, dir: &Path) -> Result<Vec<String>, String> {
        let mut skipped = Vec::new();
        for entry in walkdir::WalkDir::new(dir)
            .into_iter()
            .filter_map(|e| e.ok())
        {
            let path = entry.path();
            if path.components().any(|c| c.as_os_str() == "target") {
                continue;
            }
            if path.extension().and_then(|s| s.to_str()) != Some("rs") {
                continue;
            }
            let bytes = std::fs::read(path).map_err(|e| format!("read {}: {e}", path.display()))?;
            let interest = file_interest(&bytes);
            if interest == FileInterest::None {
                continue;
            }
            let parsed = String::from_utf8(bytes)
                .ok()
                .and_then(|text| syn::parse_file(&text).ok());
            match parsed {
                Some(file) => self.collect_source(&file)?,
                None if interest == FileInterest::Annotated => {
                    return Err(format!(
                        "{} cannot be decoded or parsed but declares \
                         #[java_struct]/#[java_enum]; the generated-type set would be \
                         incomplete",
                        path.display()
                    ));
                }
                None => skipped.push(path.display().to_string()),
            }
        }
        Ok(skipped)
    }

    fn struct_names(&self) -> BTreeSet<&str> {
        self.structs.keys().map(String::as_str).collect()
    }

    fn enum_names(&self) -> BTreeSet<&str> {
        self.enums.keys().map(String::as_str).collect()
    }

    /// Pass 2: classify every field against the complete name sets, then solve
    /// size/align/offset for every struct.
    ///
    /// Returns the structs sorted by Rust name. This is the single source of
    /// truth for offsets; nothing computed during pass 1 survives.
    pub fn finalize_layout(&self) -> Result<BTreeMap<String, StructInfo>, String> {
        let struct_names = self.struct_names();
        let enum_names = self.enum_names();

        // Classify first: a field of an unknown type must fail before any
        // arithmetic happens, otherwise the error surfaces as a wrong size.
        let mut kinds: BTreeMap<String, Vec<FieldKind>> = BTreeMap::new();
        for (name, raw) in &self.structs {
            let mut resolved = Vec::with_capacity(raw.fields.len());
            for field in &raw.fields {
                let kind =
                    classify_type(&field.rust_type, &struct_names, &enum_names, &self.aliases)
                        .map_err(|e| {
                            // Structure + field + type: the three things needed to
                            // find the offending declaration without reading the pass.
                            format!("{name}.{}: {e}", field.rust_name)
                        })?;
                resolved.push(kind);
            }
            kinds.insert(name.clone(), resolved);
        }

        let explicit_align: BTreeMap<String, Option<u64>> = self
            .structs
            .iter()
            .map(|(name, raw)| (name.clone(), raw.explicit_align))
            .collect();
        let mut solver = Solver {
            kinds: &kinds,
            explicit_align: &explicit_align,
            memo: BTreeMap::new(),
            stack: Vec::new(),
        };

        let mut out = BTreeMap::new();
        for (name, raw) in &self.structs {
            let (size, align) = solver.solve(name)?;
            let mut offset: u64 = 0;
            let mut fields = Vec::with_capacity(raw.fields.len());
            for (field, kind) in raw.fields.iter().zip(kinds[name].iter()) {
                let field_align = kind_align(kind, &solver.memo);
                let field_size = kind_size(kind, &solver.memo);
                offset = align_up(offset, field_align);
                fields.push(FieldInfo {
                    rust_name: field.rust_name.clone(),
                    java_name: field
                        .java_name
                        .clone()
                        .unwrap_or_else(|| rust_field_to_java(&field.rust_name)),
                    rust_type: field.rust_type.clone(),
                    java_type: kind_java_type(kind, &self.structs),
                    offset,
                    size: field_size,
                    kind: kind.clone(),
                    skip: field.skip,
                });
                offset += field_size;
            }
            out.insert(
                name.clone(),
                StructInfo {
                    name: name.clone(),
                    java_name: raw.java_name.clone(),
                    fields,
                    size,
                    align,
                    package: raw.package.clone(),
                },
            );
        }
        Ok(out)
    }
}

/// How much a source file matters to the scan, decided from its raw bytes.
///
/// `#[java_struct]` and `#[java_enum]` are plain ASCII, so the check works
/// even on a file that is not valid UTF-8 — which is exactly when it is
/// needed (a tree mid-edit must not make the generator guess).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum FileInterest {
    /// Mentions neither an annotation nor an alias: cannot matter.
    None,
    /// May declare `pub type` aliases only.
    Aliases,
    /// Declares at least one annotated type.
    Annotated,
}

fn file_interest(bytes: &[u8]) -> FileInterest {
    let contains = |needle: &[u8]| bytes.windows(needle.len()).any(|w| w == needle);
    if contains(b"java_struct") || contains(b"java_enum") {
        FileInterest::Annotated
    } else if contains(b"pub type") {
        FileInterest::Aliases
    } else {
        FileInterest::None
    }
}

/// Size/alignment solver over the classified field kinds.
///
/// Recursion is memoised, so a struct reached through several paths is solved
/// once; a struct reached while it is still being solved is a by-value cycle,
/// which `#[repr(C)]` cannot represent and which is reported instead of
/// overflowing the stack.
struct Solver<'a> {
    kinds: &'a BTreeMap<String, Vec<FieldKind>>,
    explicit_align: &'a BTreeMap<String, Option<u64>>,
    memo: BTreeMap<String, (u64, u64)>,
    stack: Vec<String>,
}

impl Solver<'_> {
    fn solve(&mut self, name: &str) -> Result<(u64, u64), String> {
        if let Some(&solved) = self.memo.get(name) {
            return Ok(solved);
        }
        if self.stack.iter().any(|n| n == name) {
            let mut cycle = self.stack.clone();
            cycle.push(name.to_string());
            return Err(format!(
                "recursive by-value struct definition: {}",
                cycle.join(" -> ")
            ));
        }
        let field_kinds = self
            .kinds
            .get(name)
            .ok_or_else(|| format!("struct `{name}` has no classified fields"))?
            .clone();

        self.stack.push(name.to_string());
        let mut offset: u64 = 0;
        let mut max_align: u64 = 1;
        for kind in &field_kinds {
            let field_align = self.kind_align(kind)?;
            let field_size = self.kind_size(kind)?;
            offset = align_up(offset, field_align);
            offset += field_size;
            max_align = max_align.max(field_align);
        }
        self.stack.pop();

        let align = match self.explicit_align.get(name).copied().flatten() {
            // `#[repr(align(N))]` can only raise the alignment.
            Some(n) => max_align.max(n),
            None => max_align,
        };
        let solved = (align_up(offset, align), align);
        self.memo.insert(name.to_string(), solved);
        Ok(solved)
    }

    fn kind_size(&mut self, kind: &FieldKind) -> Result<u64, String> {
        Ok(match kind {
            FieldKind::Double | FieldKind::U64 | FieldKind::I64 => 8,
            FieldKind::Float | FieldKind::U32 | FieldKind::I32 | FieldKind::Enum(_) => 4,
            FieldKind::Short => 2,
            FieldKind::Byte | FieldKind::Bool => 1,
            FieldKind::Struct(name) => self.solve(name)?.0,
            FieldKind::Array(inner, n) => self.kind_size(inner)? * (*n as u64),
        })
    }

    fn kind_align(&mut self, kind: &FieldKind) -> Result<u64, String> {
        Ok(match kind {
            FieldKind::Double | FieldKind::U64 | FieldKind::I64 => 8,
            FieldKind::Float | FieldKind::U32 | FieldKind::I32 | FieldKind::Enum(_) => 4,
            FieldKind::Short => 2,
            FieldKind::Byte | FieldKind::Bool => 1,
            FieldKind::Struct(name) => self.solve(name)?.1,
            FieldKind::Array(inner, _) => self.kind_align(inner)?,
        })
    }
}

/// Size of a field kind once all struct sizes are solved.
fn kind_size(kind: &FieldKind, solved: &BTreeMap<String, (u64, u64)>) -> u64 {
    match kind {
        FieldKind::Double | FieldKind::U64 | FieldKind::I64 => 8,
        FieldKind::Float | FieldKind::U32 | FieldKind::I32 | FieldKind::Enum(_) => 4,
        FieldKind::Short => 2,
        FieldKind::Byte | FieldKind::Bool => 1,
        // Every `Struct` name was solved before this is called; a missing
        // entry would mean the solver skipped it, so falling back is only a
        // safety net and never part of a successful run.
        FieldKind::Struct(name) => solved.get(name).map(|(size, _)| *size).unwrap_or(0),
        FieldKind::Array(inner, n) => kind_size(inner, solved) * (*n as u64),
    }
}

/// Alignment of a field kind once all struct alignments are solved.
fn kind_align(kind: &FieldKind, solved: &BTreeMap<String, (u64, u64)>) -> u64 {
    match kind {
        FieldKind::Double | FieldKind::U64 | FieldKind::I64 => 8,
        FieldKind::Float | FieldKind::U32 | FieldKind::I32 | FieldKind::Enum(_) => 4,
        FieldKind::Short => 2,
        FieldKind::Byte | FieldKind::Bool => 1,
        FieldKind::Struct(name) => solved.get(name).map(|(_, align)| *align).unwrap_or(1),
        FieldKind::Array(inner, _) => kind_align(inner, solved),
    }
}

fn align_up(offset: u64, align: u64) -> u64 {
    if align == 0 {
        return offset;
    }
    (offset + align - 1) & !(align - 1)
}

pub fn run(workspace_root: &Path, output_dir: Option<&str>) -> Result<String, String> {
    // Pass 1: names of every annotated type in the workspace (both crates that
    // declare the FFI value types and anything that re-annotates them).
    let mut registry = TypeRegistry::default();
    let skipped = registry.collect_dir(&workspace_root.join("crates"))?;

    // Pass 2: layout from the complete name sets.
    let structs = registry.finalize_layout()?;
    let enums = &registry.enums;

    let out_base = match output_dir {
        Some(d) => PathBuf::from(d),
        // No explicit output dir: generate under <workspace>/target/javagen
        // (created on demand by the create_dir_all call below).
        None => workspace_root.join("target/javagen"),
    };
    std::fs::create_dir_all(&out_base).map_err(|e| format!("mkdir {}: {e}", out_base.display()))?;

    let mut count = 0usize;
    for s in structs.values() {
        let java = gen_struct_java(s, &structs)?;
        let path = package_dir(&out_base, &s.package).join(format!("{}.java", s.java_name));
        std::fs::create_dir_all(path.parent().unwrap())
            .map_err(|e| format!("mkdir {}: {e}", path.display()))?;
        std::fs::write(&path, &java).map_err(|e| format!("write {}: {e}", path.display()))?;
        count += 1;
    }
    for e in enums.values() {
        let java = gen_enum_java(e);
        let path = package_dir(&out_base, &e.package).join(format!("{}.java", e.java_name));
        std::fs::create_dir_all(path.parent().unwrap())
            .map_err(|e| format!("mkdir {}: {e}", path.display()))?;
        std::fs::write(&path, &java).map_err(|e| format!("write {}: {e}", path.display()))?;
        count += 1;
    }

    // Every generated class holds a `NativeMemory` view over its native struct.
    // Emit the helper alongside them: the tree used to reference
    // `org.polaris2023.mps_rigid_body.util.NativeMemory`, which existed nowhere
    // in the repository, so the output could not be compiled by anyone — and
    // nothing ever tried to.
    let util_dir = package_dir(&out_base, NATIVE_MEMORY_PACKAGE);
    std::fs::create_dir_all(&util_dir).map_err(|e| format!("mkdir {}: {e}", util_dir.display()))?;
    let util_path = util_dir.join("NativeMemory.java");
    std::fs::write(&util_path, NATIVE_MEMORY_SOURCE)
        .map_err(|e| format!("write {}: {e}", util_path.display()))?;
    count += 1;

    let mut report = format!(
        "xtask gen-java: {} classes → {}\n  ({} structs, {} enums)",
        count,
        out_base.display(),
        structs.len(),
        enums.len()
    );
    if !skipped.is_empty() {
        report.push_str(&format!(
            "\n  note: {} file(s) could not be parsed and declare no annotated type; \
             their `pub type` aliases were not collected:",
            skipped.len()
        ));
        for path in &skipped {
            let shown = path
                .strip_prefix(&format!("{}\\", workspace_root.display()))
                .unwrap_or(path);
            report.push_str(&format!("\n    {shown}"));
        }
    }
    Ok(report)
}

/// Java package of the helper every generated class depends on.
const NATIVE_MEMORY_PACKAGE: &str = "org.polaris2023.mps_rigid_body.util";

/// Source of `NativeMemory`, emitted next to the generated value classes.
///
/// The generated classes view a `#[repr(C)]` struct as `(NativeMemory, offset)`
/// and call `getDouble(offset + field_offset)`; without this class the output
/// cannot be compiled. `sun.misc.Unsafe` is reached reflectively so the file
/// compiles on every supported JDK (8 though 22) without a compile-time
/// dependency on `jdk.unsupported` internals.
const NATIVE_MEMORY_SOURCE: &str = r#"package org.polaris2023.mps_rigid_body.util;

import java.lang.reflect.Field;

/**
 * Bounds-checked view over a native struct, generated by {@code xtask gen-java}.
 *
 * <p>Offsets passed to the accessors are relative to {@link #address()}; the
 * caller owns the memory and must keep it alive for the lifetime of this view.
 */
public final class NativeMemory {
    private static final sun.misc.Unsafe UNSAFE;

    static {
        try {
            Field field = sun.misc.Unsafe.class.getDeclaredField("theUnsafe");
            field.setAccessible(true);
            UNSAFE = (sun.misc.Unsafe) field.get(null);
        } catch (ReflectiveOperationException error) {
            throw new IllegalStateException("sun.misc.Unsafe is unavailable", error);
        }
    }

    private final long address;
    private final long byteSize;

    public NativeMemory(long address, long byteSize) {
        if (address == 0L) {
            throw new IllegalArgumentException("native address is null");
        }
        if (byteSize <= 0L) {
            throw new IllegalArgumentException("byteSize must be positive, got " + byteSize);
        }
        this.address = address;
        this.byteSize = byteSize;
    }

    public long address() {
        return address;
    }

    public long byteSize() {
        return byteSize;
    }

    private long checkedOffset(long offset, long width) {
        if (offset < 0L || width <= 0L || offset + width > byteSize) {
            throw new IndexOutOfBoundsException(
                    "offset " + offset + " (width " + width + ") exceeds " + byteSize);
        }
        return address + offset;
    }

    public boolean getBool(long offset) {
        return getByte(offset) != 0;
    }

    public byte getByte(long offset) {
        return UNSAFE.getByte(checkedOffset(offset, 1L));
    }

    public short getShort(long offset) {
        return UNSAFE.getShort(checkedOffset(offset, 2L));
    }

    public int getInt(long offset) {
        return UNSAFE.getInt(checkedOffset(offset, 4L));
    }

    public long getLong(long offset) {
        return UNSAFE.getLong(checkedOffset(offset, 8L));
    }

    public float getFloat(long offset) {
        return UNSAFE.getFloat(checkedOffset(offset, 4L));
    }

    public double getDouble(long offset) {
        return UNSAFE.getDouble(checkedOffset(offset, 8L));
    }

    public void putBool(long offset, boolean value) {
        putByte(offset, (byte) (value ? 1 : 0));
    }

    public void putByte(long offset, byte value) {
        UNSAFE.putByte(checkedOffset(offset, 1L), value);
    }

    public void putShort(long offset, short value) {
        UNSAFE.putShort(checkedOffset(offset, 2L), value);
    }

    public void putInt(long offset, int value) {
        UNSAFE.putInt(checkedOffset(offset, 4L), value);
    }

    public void putLong(long offset, long value) {
        UNSAFE.putLong(checkedOffset(offset, 8L), value);
    }

    public void putFloat(long offset, float value) {
        UNSAFE.putFloat(checkedOffset(offset, 4L), value);
    }

    public void putDouble(long offset, double value) {
        UNSAFE.putDouble(checkedOffset(offset, 8L), value);
    }
}
"#;

fn has_attr(attrs: &[syn::Attribute], name: &str) -> bool {
    attrs.iter().any(|a| {
        if let Some(p) = a.path().get_ident() {
            p == name
        } else {
            false
        }
    })
}

/// Read `#[java_struct(package = "org.x.y")]` (or `#[java_enum(...)]`) and
/// return the named string argument, if present.
///
/// `key` is `package` or `class`; the macro crate rejects every other key, so
/// anything else in the attribute cannot be reached here.
fn attr_string(attrs: &[syn::Attribute], attr_name: &str, key: &str) -> Option<String> {
    for a in attrs {
        if !a.path().is_ident(attr_name) {
            continue;
        }
        // Accept `#[java_struct(package = "X")]` (Meta::List) and, for
        // `package` only, `#[java_struct = "X"]` (Meta::NameValue).
        match &a.meta {
            syn::Meta::List(ml) => {
                let mut found: Option<String> = None;
                let _ = ml.parse_nested_meta(|meta| {
                    if meta.path.is_ident(key)
                        && let Ok(v) = meta.value()?.parse::<syn::LitStr>()
                    {
                        found = Some(v.value());
                    }
                    Ok(())
                });
                if let Some(p) = found {
                    return Some(p);
                }
            }
            syn::Meta::NameValue(nv) if key == "package" && nv.path.is_ident("package") => {
                if let syn::Expr::Lit(expr) = &nv.value
                    && let syn::Lit::Str(s) = &expr.lit
                {
                    return Some(s.value());
                }
            }
            _ => {}
        }
    }
    None
}

/// `#[java_field(skip)]` / `#[java_field(name = "...")]` → `(skip, name)`.
fn attr_field_options(attrs: &[syn::Attribute]) -> (bool, Option<String>) {
    let mut skip = false;
    let mut name = None;
    for a in attrs {
        if !a.path().is_ident("java_field") {
            continue;
        }
        if let syn::Meta::List(ml) = &a.meta {
            let _ = ml.parse_nested_meta(|meta| {
                if meta.path.is_ident("skip") {
                    skip = true;
                } else if meta.path.is_ident("name")
                    && let Ok(v) = meta.value()?.parse::<syn::LitStr>()
                {
                    name = Some(v.value());
                }
                Ok(())
            });
        }
    }
    (skip, name)
}

fn is_repr_c(attrs: &[syn::Attribute]) -> bool {
    attrs.iter().any(|a| {
        if a.path().is_ident("repr")
            && let syn::Meta::List(ml) = &a.meta
        {
            return ml.tokens.to_string().contains("C");
        }
        false
    })
}

/// Extract `align(N)` from `#[repr(C, align(N))]` or `#[repr(align(N))]`.
fn repr_align(attrs: &[syn::Attribute]) -> Option<u64> {
    for a in attrs {
        if a.path().is_ident("repr")
            && let syn::Meta::List(ml) = &a.meta
        {
            let tokens = ml.tokens.to_string();
            // Look for `align(N)` (allow spaces: `align ( 64 )`).
            if let Some(pos) = tokens.find("align") {
                let after = &tokens[pos + "align".len()..];
                if let Some(paren_pos) = after.find('(')
                    && let Some(end_pos) = after[paren_pos + 1..].find(')')
                    && let Ok(n) = after[paren_pos + 1..paren_pos + 1 + end_pos]
                        .trim()
                        .parse::<u64>()
                {
                    return Some(n);
                }
            }
        }
    }
    None
}

fn is_pub(vis: &Visibility) -> bool {
    matches!(vis, Visibility::Public(_))
}

/// Pass-1 struct parsing: names, package and raw field spellings only.
///
/// A `#[java_struct]` tuple struct is rejected: the C layout of unnamed fields
/// is never emitted, so laying it out would mean guessing.
fn parse_struct(s: &ItemStruct) -> Result<RawStruct, String> {
    let name = s.ident.to_string();
    // `class = "..."` overrides the generated Java class name.
    let java_name =
        attr_string(&s.attrs, "java_struct", "class").unwrap_or_else(|| rust_to_pascal(&name));
    let package = attr_string(&s.attrs, "java_struct", "package")
        .unwrap_or_else(|| JAVA_PACKAGE_DEFAULT.to_string());

    let mut fields = Vec::new();
    for f in &s.fields {
        let Some(ident) = &f.ident else {
            return Err(format!(
                "{name}: `#[java_struct]` requires a struct with named fields"
            ));
        };
        // `#[java_field(skip)]` suppresses the Java accessors only; the field
        // still occupies its (possibly padded) bytes in the C layout.
        let (skip, java_name) = attr_field_options(&f.attrs);
        fields.push(RawField {
            rust_name: ident.to_string(),
            rust_type: f.ty.to_token_stream().to_string().replace(' ', ""),
            java_name,
            skip,
        });
    }

    Ok(RawStruct {
        name,
        java_name,
        package,
        fields,
        explicit_align: repr_align(&s.attrs),
    })
}

fn parse_enum(e: &ItemEnum) -> Result<EnumInfo, String> {
    let name = e.ident.to_string();
    let java_name =
        attr_string(&e.attrs, "java_enum", "class").unwrap_or_else(|| rust_to_pascal(&name));
    let package = attr_string(&e.attrs, "java_enum", "package")
        .unwrap_or_else(|| JAVA_PACKAGE_DEFAULT.to_string());
    let mut variants: Vec<(String, i64)> = Vec::new();
    for v in &e.variants {
        let vname = v.ident.to_string();
        let value: i64 = match &v.discriminant {
            Some((_id, expr)) => {
                let s = expr.to_token_stream().to_string().replace(' ', "");
                s.parse::<i64>().unwrap_or(0)
            }
            None => {
                if variants.is_empty() {
                    0
                } else {
                    variants.last().unwrap().1 + 1
                }
            }
        };
        variants.push((vname, value));
    }
    Ok(EnumInfo {
        name,
        java_name,
        variants,
        package,
    })
}

/// Follow `pub type` aliases to the type they ultimately denote.
///
/// Returns the input unchanged when `name` is not an alias; a self-referential
/// alias chain is cut off at the first repeated name so the caller's strict
/// unknown-type check reports it instead of looping.
fn resolve_alias(name: &str, aliases: &BTreeMap<String, String>) -> String {
    let mut current = name.to_string();
    let mut seen: BTreeSet<String> = BTreeSet::new();
    while let Some(target) = aliases.get(&current) {
        if !seen.insert(current.clone()) {
            break;
        }
        current = target.clone();
    }
    current
}

/// Classify one Rust field type against the complete workspace name sets.
///
/// An unknown type is an `Err` (the message names the type; the caller adds
/// the struct and field). It used to return `FieldKind::U64`, which turned an
/// unresolved type into a plausible-looking 8-byte field and mis-aligned
/// everything after it.
fn classify_type(
    rust: &str,
    struct_names: &BTreeSet<&str>,
    enum_names: &BTreeSet<&str>,
    aliases: &BTreeMap<String, String>,
) -> Result<FieldKind, String> {
    let r = rust.trim();
    let resolved = resolve_alias(r, aliases);
    if resolved != r {
        // A `pub type X = Y;` may stand for a primitive, a struct, or even an
        // array type, so re-run the whole classification on the target.
        return classify_type(&resolved, struct_names, enum_names, aliases);
    }

    // Array `[T; N]`.
    if let Some(inner) = r.strip_prefix('[').and_then(|s| s.strip_suffix(']')) {
        let (ty_str, n_str) = match inner.rfind(';') {
            Some(pos) => (&inner[..pos], &inner[pos + 1..]),
            None => return Err(format!("malformed array type `{r}`")),
        };
        let n = n_str
            .trim()
            .parse::<usize>()
            .map_err(|_| format!("array length in `{r}` is not a literal usize"))?;
        let elem = classify_type(ty_str.trim(), struct_names, enum_names, aliases)?;
        return Ok(FieldKind::Array(Box::new(elem), n));
    }

    match r {
        "f64" => Ok(FieldKind::Double),
        "f32" => Ok(FieldKind::Float),
        "u8" | "i8" => Ok(FieldKind::Byte),
        "u16" | "i16" => Ok(FieldKind::Short),
        "u32" => Ok(FieldKind::U32),
        "i32" => Ok(FieldKind::I32),
        "u64" | "usize" => Ok(FieldKind::U64),
        "i64" | "isize" => Ok(FieldKind::I64),
        // `Bool` is the crate's `#[repr(C)] struct Bool(u8)`, not a
        // `#[java_struct]`: it is emitted into the header as a 1-byte struct.
        "bool" | "Bool" => Ok(FieldKind::Bool),
        other => {
            if enum_names.contains(other) {
                Ok(FieldKind::Enum(other.to_string()))
            } else if struct_names.contains(other) {
                Ok(FieldKind::Struct(other.to_string()))
            } else {
                Err(format!("unknown field type `{other}`"))
            }
        }
    }
}

fn kind_java_type(kind: &FieldKind, structs: &BTreeMap<String, RawStruct>) -> String {
    match kind {
        FieldKind::Double => "double".into(),
        FieldKind::Float => "float".into(),
        FieldKind::Byte => "byte".into(),
        FieldKind::Short => "short".into(),
        FieldKind::U32 | FieldKind::I32 | FieldKind::Enum(_) => "int".into(),
        FieldKind::U64 | FieldKind::I64 => "long".into(),
        FieldKind::Bool => "boolean".into(),
        FieldKind::Struct(name) => structs
            .get(name)
            .map(|s| s.java_name.clone())
            .unwrap_or_else(|| rust_to_pascal(name)),
        // Array accessors are generated per element kind (see `array_element`);
        // this value is only the fallback spelling.
        FieldKind::Array(inner, _) => format!("{}[]", kind_java_type(inner, structs)),
    }
}

/// `org.polaris2023.mps.ffi` → `<root>/org/polaris2023/mps/ffi`.
fn package_dir(root: &Path, package: &str) -> PathBuf {
    let mut dir = root.to_path_buf();
    for seg in package.split('.') {
        dir = dir.join(seg);
    }
    dir
}

fn rust_to_pascal(s: &str) -> String {
    // Vec3 → Vec3 (already Pascal). snake_case → PascalCase.
    let mut out = String::new();
    let mut upper = true;
    for ch in s.chars() {
        if ch == '_' {
            upper = true;
            continue;
        }
        if upper {
            out.push(ch.to_ascii_uppercase());
            upper = false;
        } else {
            out.push(ch);
        }
    }
    out
}

fn rust_field_to_java(s: &str) -> String {
    // snake_case → camelCase for getter/setter name base
    let mut chars = s.chars();
    let first = chars
        .next()
        .map(|c| c.to_ascii_lowercase())
        .unwrap_or_default();
    let rest: String = chars.collect();
    let mut out = String::new();
    out.push(first);
    // Convert rest: _x → X (camelCase)
    let mut upper = false;
    for ch in rest.chars() {
        if ch == '_' {
            upper = true;
            continue;
        }
        if upper {
            out.push(ch.to_ascii_uppercase());
            upper = false;
        } else {
            out.push(ch);
        }
    }
    out
}

fn gen_enum_java(e: &EnumInfo) -> String {
    let mut sb = String::new();
    sb.push_str("// Auto-generated by `cargo run -p xtask -- gen-java`. Do NOT edit by hand.\n");
    sb.push_str(&format!("package {};\n\n", e.package));
    sb.push_str(&format!("public final class {} {{\n", e.java_name));
    sb.push_str(&format!("    private {}() {{}}\n\n", e.java_name));
    for (vn, val) in &e.variants {
        sb.push_str(&format!(
            "    public static final int {} = {};\n",
            pascal_to_screaming_snake(vn),
            val
        ));
    }
    sb.push('\n');
    sb.push_str("    public static int fromRaw(int raw) {\n        return raw;\n    }\n\n");
    sb.push_str("    public static int toRaw(int value) {\n        return value;\n    }\n");
    sb.push_str("}\n");
    sb
}

fn gen_struct_java(
    s: &StructInfo,
    structs: &BTreeMap<String, StructInfo>,
) -> Result<String, String> {
    let mut sb = String::new();
    sb.push_str("// Auto-generated by `cargo run -p xtask -- gen-java`. Do NOT edit by hand.\n");
    sb.push_str(&format!("package {};\n\n", s.package));
    sb.push_str("import org.polaris2023.mps_rigid_body.util.NativeMemory;\n\n");

    sb.push_str(&format!("public final class {} {{\n", s.java_name));
    sb.push_str(&format!(
        "    public static final long SIZEOF = {}L;\n",
        s.size
    ));
    // The native struct's alignment, for hosts that place it inside a buffer
    // of their own.
    sb.push_str(&format!(
        "    public static final long ALIGNOF = {}L;\n\n",
        s.align
    ));
    sb.push_str("    private final NativeMemory mem;\n");
    sb.push_str("    private final long offset;\n\n");

    // Constructor from a NativeMemory + offset (mirrors VoxelBuildStats/statsFrom idiom)
    sb.push_str(&format!(
        "    public {jt}(NativeMemory mem, long offset) {{\n        this.mem = mem;\n        this.offset = offset;\n    }}\n\n",
        jt = s.java_name
    ));

    sb.push_str("    public static long sizeOf() {\n        return SIZEOF;\n    }\n\n");
    sb.push_str("    public NativeMemory mem() {\n        return mem;\n    }\n\n");
    sb.push_str("    public long offset() {\n        return offset;\n    }\n\n");

    for f in &s.fields {
        if f.skip {
            continue;
        }
        gen_getter(&mut sb, s, f, structs)?;
        gen_setter(&mut sb, s, f, structs)?;
    }

    sb.push_str("}\n");
    Ok(sb)
}

fn gen_getter(
    sb: &mut String,
    owner: &StructInfo,
    f: &FieldInfo,
    structs: &BTreeMap<String, StructInfo>,
) -> Result<(), String> {
    let getter_name = f.java_name.clone(); // camelCase: x, y, halfExtents
    // Document the Rust field this accessor maps to, so a reader of the
    // generated class can find the declaration without guessing.
    sb.push_str(&format!(
        "    /** `{rust}: {ty}` — offset {off}, {size} bytes. */\n",
        rust = f.rust_name,
        ty = f.rust_type,
        off = f.offset,
        size = f.size,
    ));
    match &f.kind {
        FieldKind::Double => {
            sb.push_str(&format!(
                "    public double {g}() {{\n        return mem.getDouble(offset + {off}L);\n    }}\n\n",
                g = getter_name,
                off = f.offset,
            ));
        }
        FieldKind::Float => {
            sb.push_str(&format!(
                "    public float {g}() {{\n        return mem.getFloat(offset + {off}L);\n    }}\n\n",
                g = getter_name,
                off = f.offset,
            ));
        }
        FieldKind::Byte => {
            sb.push_str(&format!(
                "    public byte {g}() {{\n        return mem.getByte(offset + {off}L);\n    }}\n\n",
                g = getter_name,
                off = f.offset,
            ));
        }
        FieldKind::Short => {
            sb.push_str(&format!(
                "    public short {g}() {{\n        return mem.getShort(offset + {off}L);\n    }}\n\n",
                g = getter_name,
                off = f.offset,
            ));
        }
        FieldKind::U32 | FieldKind::I32 | FieldKind::Enum(_) => {
            sb.push_str(&format!(
                "    public int {g}() {{\n        return mem.getInt(offset + {off}L);\n    }}\n\n",
                g = getter_name,
                off = f.offset,
            ));
        }
        FieldKind::U64 | FieldKind::I64 => {
            sb.push_str(&format!(
                "    public long {g}() {{\n        return mem.getLong(offset + {off}L);\n    }}\n\n",
                g = getter_name,
                off = f.offset,
            ));
        }
        FieldKind::Bool => {
            sb.push_str(&format!(
                "    public boolean {g}() {{\n        return mem.getBool(offset + {off}L);\n    }}\n\n",
                g = getter_name,
                off = f.offset,
            ));
        }
        FieldKind::Struct(_) => {
            // Return a nested wrapper reusing the same NativeMemory at offset
            let java_type = f.java_type.clone();
            sb.push_str(&format!(
                "    public {jt} {g}() {{\n        return new {jt}(mem, offset + {off}L);\n    }}\n\n",
                jt = java_type,
                g = getter_name,
                off = f.offset,
            ));
        }
        FieldKind::Array(inner, n) => {
            let element = array_element(inner, structs, owner)?;
            sb.push_str(&format!(
                "    public {jt}[] {g}() {{\n        {jt}[] out = new {jt}[{n}];\n        for (int i = 0; i < {n}; i++) {{\n            long at = offset + {off}L + (long) i * {es}L;\n            out[i] = {read};\n        }}\n        return out;\n    }}\n\n",
                jt = element.java_type,
                g = getter_name,
                n = n,
                off = f.offset,
                es = element.width,
                read = element.read,
            ));
        }
    }
    Ok(())
}

fn gen_setter(
    sb: &mut String,
    owner: &StructInfo,
    f: &FieldInfo,
    structs: &BTreeMap<String, StructInfo>,
) -> Result<(), String> {
    let setter_name = format!("set{}", capitalize_first(&f.java_name));
    match &f.kind {
        FieldKind::Double => {
            sb.push_str(&format!(
                "    public void {g}(double value) {{\n        mem.putDouble(offset + {off}L, value);\n    }}\n\n",
                g = setter_name,
                off = f.offset,
            ));
        }
        FieldKind::Float => {
            sb.push_str(&format!(
                "    public void {g}(float value) {{\n        mem.putFloat(offset + {off}L, value);\n    }}\n\n",
                g = setter_name,
                off = f.offset,
            ));
        }
        FieldKind::Byte => {
            sb.push_str(&format!(
                "    public void {g}(byte value) {{\n        mem.putByte(offset + {off}L, value);\n    }}\n\n",
                g = setter_name,
                off = f.offset,
            ));
        }
        FieldKind::Short => {
            sb.push_str(&format!(
                "    public void {g}(short value) {{\n        mem.putShort(offset + {off}L, value);\n    }}\n\n",
                g = setter_name,
                off = f.offset,
            ));
        }
        FieldKind::U32 | FieldKind::I32 | FieldKind::Enum(_) => {
            sb.push_str(&format!(
                "    public void {g}(int value) {{\n        mem.putInt(offset + {off}L, value);\n    }}\n\n",
                g = setter_name,
                off = f.offset,
            ));
        }
        FieldKind::U64 | FieldKind::I64 => {
            sb.push_str(&format!(
                "    public void {g}(long value) {{\n        mem.putLong(offset + {off}L, value);\n    }}\n\n",
                g = setter_name,
                off = f.offset,
            ));
        }
        FieldKind::Bool => {
            sb.push_str(&format!(
                "    public void {g}(boolean value) {{\n        mem.putBool(offset + {off}L, value);\n    }}\n\n",
                g = setter_name,
                off = f.offset,
            ));
        }
        FieldKind::Struct(_) => {
            // Copy the nested struct byte by byte through NativeMemory.
            //
            // The previous 8-byte-chunk loop rounded the copy up to a multiple
            // of 8, so a nested struct whose size is not 8-aligned (e.g. nine
            // `u32` fields, size 36) wrote up to 4 bytes past its own end —
            // into whatever field the C layout placed next.
            let jt = f.java_type.clone();
            sb.push_str(&format!(
                "    public void {g}({jt} value) {{\n        for (long k = 0L; k < {sz}L; k++) {{\n            mem.putByte(offset + {off}L + k, value.mem().getByte(value.offset() + k));\n        }}\n    }}\n\n",
                g = setter_name,
                jt = jt,
                off = f.offset,
                sz = f.size,
            ));
        }
        FieldKind::Array(inner, n) => {
            let element = array_element(inner, structs, owner)?;
            sb.push_str(&format!(
                "    public void {g}({jt}[] values) {{\n        if (values.length != {n}) {{\n            throw new IllegalArgumentException(\"{g} expects {n} elements, got \" + values.length);\n        }}\n        for (int i = 0; i < {n}; i++) {{\n            long at = offset + {off}L + (long) i * {es}L;\n            {write}\n        }}\n    }}\n\n",
                g = setter_name,
                jt = element.java_type,
                n = n,
                off = f.offset,
                es = element.width,
                write = element.write,
            ));
        }
    }
    Ok(())
}

/// Java element type and the read/write statements for one array element.
struct ArrayElement {
    java_type: String,
    /// Bytes per element (the align/size the C layout gives the element type).
    width: u64,
    /// Expression reading one element from a `long at` byte offset.
    read: String,
    /// Statements storing `values[i]` at a `long at` byte offset.
    write: String,
}

fn array_element(
    kind: &FieldKind,
    structs: &BTreeMap<String, StructInfo>,
    owner: &StructInfo,
) -> Result<ArrayElement, String> {
    let element = match kind {
        FieldKind::Double => ArrayElement {
            java_type: "double".into(),
            width: 8,
            read: "mem.getDouble(at)".into(),
            write: "mem.putDouble(at, values[i]);".into(),
        },
        FieldKind::Float => ArrayElement {
            java_type: "float".into(),
            width: 4,
            read: "mem.getFloat(at)".into(),
            write: "mem.putFloat(at, values[i]);".into(),
        },
        FieldKind::Byte => ArrayElement {
            java_type: "byte".into(),
            width: 1,
            read: "mem.getByte(at)".into(),
            write: "mem.putByte(at, values[i]);".into(),
        },
        FieldKind::Short => ArrayElement {
            java_type: "short".into(),
            width: 2,
            read: "mem.getShort(at)".into(),
            write: "mem.putShort(at, values[i]);".into(),
        },
        FieldKind::U32 | FieldKind::I32 | FieldKind::Enum(_) => ArrayElement {
            java_type: "int".into(),
            width: 4,
            read: "mem.getInt(at)".into(),
            write: "mem.putInt(at, values[i]);".into(),
        },
        FieldKind::U64 | FieldKind::I64 => ArrayElement {
            java_type: "long".into(),
            width: 8,
            read: "mem.getLong(at)".into(),
            write: "mem.putLong(at, values[i]);".into(),
        },
        FieldKind::Bool => ArrayElement {
            java_type: "boolean".into(),
            width: 1,
            read: "mem.getBool(at)".into(),
            write: "mem.putBool(at, values[i]);".into(),
        },
        FieldKind::Struct(name) => {
            let nested = structs.get(name).ok_or_else(|| {
                format!("{}: array element type `{name}` has no layout", owner.name)
            })?;
            ArrayElement {
                java_type: nested.java_name.clone(),
                width: nested.size,
                read: format!("new {}(mem, at)", nested.java_name),
                write: format!(
                    "for (long k = 0L; k < {sz}L; k++) {{\n                mem.putByte(at + k, values[i].mem().getByte(values[i].offset() + k));\n            }}",
                    sz = nested.size
                ),
            }
        }
        FieldKind::Array(_, _) => {
            return Err(format!(
                "{}: nested array field types are not representable in the generated Java view",
                owner.name
            ));
        }
    };
    Ok(element)
}

fn capitalize_first(s: &str) -> String {
    let mut chars = s.chars();
    match chars.next() {
        Some(c) => c.to_ascii_uppercase().to_string() + chars.as_str(),
        None => String::new(),
    }
}

/// `KinematicPositionBased` → `KINEMATIC_POSITION_BASED` (SCREAMING_SNAKE_CASE).
fn pascal_to_screaming_snake(s: &str) -> String {
    let mut out = String::new();
    let mut prev_lower = false;
    for ch in s.chars() {
        if ch.is_ascii_uppercase() {
            if prev_lower {
                out.push('_');
            }
            out.push(ch.to_ascii_uppercase());
            prev_lower = false;
        } else {
            out.push(ch.to_ascii_uppercase());
            prev_lower = true;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Build a registry from inline Rust sources — no file access, so the
    /// tests describe layout contracts rather than the current workspace.
    fn registry(sources: &[&str]) -> TypeRegistry {
        let mut registry = TypeRegistry::default();
        for source in sources {
            let file = syn::parse_file(source).expect("inline test source must parse");
            registry
                .collect_source(&file)
                .expect("inline test source must be collectable");
        }
        registry
    }

    fn offsets(structs: &BTreeMap<String, StructInfo>, name: &str) -> Vec<(String, u64, u64)> {
        structs[name]
            .fields
            .iter()
            .map(|f| (f.rust_name.clone(), f.offset, f.size))
            .collect()
    }

    const PACKAGE: &str = "#[java_struct(package = \"org.polaris2023.mps.ffi\")]";

    #[test]
    fn forward_reference_uses_the_real_size() {
        // `Body` names `Vec3` *before* it is declared: the case that used to
        // produce `size = 8` for the field and mis-align everything after it.
        let source = format!(
            r#"
            #[repr(C)]
            {PACKAGE}
            pub struct Body {{
                pub flags: u32,
                pub position: Vec3,
                pub mass: f64,
            }}

            #[repr(C)]
            {PACKAGE}
            pub struct Vec3 {{
                pub x: f64,
                pub y: f64,
                pub z: f64,
            }}
            "#
        );
        let structs = registry(&[&source]).finalize_layout().expect("layout");

        assert_eq!(structs["Vec3"].size, 24);
        assert_eq!(structs["Vec3"].align, 8);

        assert_eq!(
            offsets(&structs, "Body"),
            vec![
                ("flags".to_string(), 0, 4),
                // padded from 4 to 8 for Vec3's alignment
                ("position".to_string(), 8, 24),
                ("mass".to_string(), 32, 8),
            ]
        );
        assert_eq!(structs["Body"].size, 40);
        assert_eq!(structs["Body"].align, 8);
    }

    #[test]
    fn alias_resolves_to_the_primitive() {
        let source = format!(
            r#"
            pub type BodyHandleRaw = u64;
            pub type NestedHandle = BodyHandleRaw;

            #[repr(C)]
            {PACKAGE}
            pub struct Hit {{
                pub feature: u32,
                pub collider: BodyHandleRaw,
                pub indirect: NestedHandle,
            }}
            "#
        );
        let structs = registry(&[&source]).finalize_layout().expect("layout");
        assert_eq!(
            offsets(&structs, "Hit"),
            vec![
                ("feature".to_string(), 0, 4),
                ("collider".to_string(), 8, 8),
                ("indirect".to_string(), 16, 8),
            ]
        );
        assert_eq!(structs["Hit"].size, 24);
        assert!(structs["Hit"].fields[1].java_type == "long");
    }

    #[test]
    fn nested_struct_padding_follows_repr_c() {
        let source = format!(
            r#"
            #[repr(C)]
            {PACKAGE}
            pub struct Inner {{
                pub a: u32,
                pub b: u32,
            }}

            #[repr(C)]
            {PACKAGE}
            pub struct Middle {{
                pub tag: u8,
                pub inner: Inner,
            }}

            #[repr(C)]
            {PACKAGE}
            pub struct Outer {{
                pub middle: Middle,
                pub tail: f32,
            }}
            "#
        );
        let structs = registry(&[&source]).finalize_layout().expect("layout");

        assert_eq!(structs["Inner"].size, 8);
        assert_eq!(structs["Inner"].align, 4);
        assert_eq!(
            offsets(&structs, "Middle"),
            vec![("tag".to_string(), 0, 1), ("inner".to_string(), 4, 8)]
        );
        assert_eq!(structs["Middle"].size, 12); // 4-byte aligned, so no tail padding to 16
        assert_eq!(structs["Middle"].align, 4);
        assert_eq!(
            offsets(&structs, "Outer"),
            vec![("middle".to_string(), 0, 12), ("tail".to_string(), 12, 4),]
        );
        assert_eq!(structs["Outer"].size, 16);
    }

    #[test]
    fn arrays_scale_size_and_keep_element_alignment() {
        let source = format!(
            r#"
            #[repr(C)]
            {PACKAGE}
            pub struct Element {{
                pub x: f64,
                pub y: f64,
            }}

            #[repr(C)]
            {PACKAGE}
            pub struct Buffer {{
                pub header: u8,
                pub values: [f64; 3],
                pub elems: [Element; 2],
            }}
            "#
        );
        let structs = registry(&[&source]).finalize_layout().expect("layout");

        assert_eq!(
            offsets(&structs, "Buffer"),
            vec![
                ("header".to_string(), 0, 1),
                // 3 * 8 bytes, aligned to f64's 8
                ("values".to_string(), 8, 24),
                // 2 * 16 bytes, aligned to Element's 8
                ("elems".to_string(), 32, 32),
            ]
        );
        assert_eq!(structs["Buffer"].size, 64);
        assert_eq!(structs["Buffer"].align, 8);
    }

    #[test]
    fn explicit_repr_align_raises_the_struct_alignment() {
        let source = r#"
            #[repr(C, align(64))]
            #[java_struct(package = "org.polaris2023.mps.ffi")]
            pub struct Padded {
                pub capacity: u64,
                pub head: u64,
                pub tail: u64,
                pub generation: u64,
                pub stride: u32,
                pub flags: u32,
            }
        "#;
        let structs = registry(&[source]).finalize_layout().expect("layout");
        assert_eq!(structs["Padded"].align, 64);
        assert_eq!(structs["Padded"].size, 64); // 40 bytes rounded up to 64
    }

    #[test]
    fn unknown_field_type_is_an_error_with_context() {
        let source = format!(
            r#"
            #[repr(C)]
            {PACKAGE}
            pub struct Broken {{
                pub count: u32,
                pub mystery: SomeUnknownHandle,
            }}
            "#
        );
        let err = registry(&[&source])
            .finalize_layout()
            .expect_err("an unknown field type must not be guessed");
        assert!(err.contains("Broken"), "missing struct name: {err}");
        assert!(err.contains("mystery"), "missing field name: {err}");
        assert!(
            err.contains("SomeUnknownHandle"),
            "missing type name: {err}"
        );
    }

    #[test]
    fn by_value_cycle_is_reported_instead_of_overflowing() {
        let source = format!(
            r#"
            #[repr(C)]
            {PACKAGE}
            pub struct A {{
                pub b: B,
            }}

            #[repr(C)]
            {PACKAGE}
            pub struct B {{
                pub a: A,
            }}
            "#
        );
        let err = registry(&[&source])
            .finalize_layout()
            .expect_err("a by-value cycle has no C layout");
        assert!(err.contains("recursive"), "unexpected error: {err}");
    }

    #[test]
    fn tuple_struct_is_rejected() {
        let source = format!(
            r#"
            #[repr(C)]
            {PACKAGE}
            pub struct Wrapped(pub u64);
            "#
        );
        let file = syn::parse_file(&source).expect("parse");
        let err = TypeRegistry::default()
            .collect_source(&file)
            .expect_err("a tuple struct has no field names to generate");
        assert!(err.contains("Wrapped"), "unexpected error: {err}");
    }

    #[test]
    fn generated_java_matches_the_solved_layout() {
        let source = format!(
            r#"
            #[repr(C)]
            {PACKAGE}
            pub struct Body {{
                pub position: Vec3,
                pub mass: f64,
            }}

            #[repr(C)]
            {PACKAGE}
            pub struct Vec3 {{
                pub x: f64,
                pub y: f64,
                pub z: f64,
            }}
            "#
        );
        let registry = registry(&[&source]);
        let structs = registry.finalize_layout().expect("layout");
        let java = gen_struct_java(&structs["Body"], &structs).expect("java");
        assert!(java.contains("SIZEOF = 32L"), "{java}");
        // `position` is a nested struct: the accessor re-views the same memory.
        assert!(java.contains("new Vec3(mem, offset + 0L)"), "{java}");
        assert!(java.contains("getDouble(offset + 24L)"), "{java}");
    }
}
