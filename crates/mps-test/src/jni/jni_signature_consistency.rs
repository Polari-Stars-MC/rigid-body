//! Static JNI declaration guard for the nine JNI smoke scenarios.
//!
//! Each scenario under `crates/mps-test/java/<scenario>/org/polaris2023/mps/` is
//! split into two files. `MPSNative.java` holds the package line, the class
//! javadoc, `public final class MPSNative`, its private constructor and the
//! `public static native` declarations - and nothing else. `MPSTest.java` holds
//! the program: `check`, `main`, every helper and every constant, with
//! `import static org.polaris2023.mps.MPSNative.*;` so the unqualified native
//! calls still resolve. The declarations are hand-maintained copies of
//! `org.polaris2023.mps.MPSNative`. The Rust side of that contract is not
//! hand-written: macro entries are `jni!` / `jni_e_c` / `jni_space!`
//! invocations in `crates/mps-jni/src`, while the four literal exports share
//! the generator's hand-written export ledger with their link/type guard.
//!
//! The canonical list therefore comes from the macros, not from a second copy of
//! the declarations: [`gen_java_natives`] is the parser `cargo run -p xtask --
//! gen-java-natives` uses to emit `target/javagen/MPSNative.natives.java`, and
//! this test includes *that same file* with a `#[path]` module declaration.
//! `crates/xtask` is a binary-only crate (no library target), so `mps-test`
//! cannot depend on it in `Cargo.toml`; a `#[path]` include keeps one parser and
//! two consumers instead of duplicating the scanner and letting the two drift.
//!
//! The guard asserts, per scenario:
//!
//! - every declared native exists in the canonical list with the **same Java
//!   signature** — return type and argument types in order, not just the name;
//! - no native is declared twice in one scenario (Java would reject that, and a
//!   duplicate is how a stale signature survives a manual edit);
//! - the declared set is non-empty (an empty block would pass every per-method
//!   check vacuously);
//! - every scenario also has an `MPSTest.java` whose program declares
//!   `public static void main` (the entry point is
//!   `org.polaris2023.mps.MPSTest`), and every `MPSNative.java` declares at
//!   least one native while declaring no `main`: a declarations file that also
//!   carries the program is exactly the shape the split removed, and a missing
//!   or empty half is a failure rather than a skip;
//! - and the parser is not silently dropping Rust invocations, so a
//!   pass cannot come from a short canonical list.
//!
//! One directory under the same root is *not* a fixture:
//! `crates/mps-test/java/quickstart/` is the host-facing walkthrough the READMEs
//! tell a reader to copy, and it keeps its program in `Quickstart.java` next to
//! the declarations instead of splitting into `MPSTest.java`. The fixture walk
//! skips it ([`tests::fixture_declaration_files`]) and
//! `quickstart_declarations_match_the_canonical_export_list` holds it to the same
//! rule separately — a declaration half is a copy of the canonical surface
//! whichever directory it lives in, so an example that only documents the API is
//! exactly the copy that drifts when the ABI moves.
//!
//! The previous version of this file compared the fixtures against a second,
//! hand-rolled Rust parser in the test itself and only checked "a declaration
//! with this name exists with this signature". That one-way check is folded into
//! the test below rather than kept next to it: two parsers of the same macro DSL
//! is exactly the kind of drift the test is meant to catch.

#[cfg(test)]
#[path = "../../../xtask/src/gen_java_natives.rs"]
#[allow(dead_code)]
pub(crate) mod gen_java_natives;

#[cfg(test)]
mod tests {
    use super::gen_java_natives;
    use crate::fixture_paths::project_root;
    use std::collections::BTreeMap;
    use std::fs;
    use std::path::{Path, PathBuf};

    /// One `public static native` declaration, in Java spelling.
    #[derive(Debug, Clone, PartialEq, Eq)]
    struct Method {
        name: String,
        ret: String,
        args: Vec<String>,
    }

    impl Method {
        fn signature(&self) -> String {
            format!("{}({}) -> {}", self.name, self.args.join(","), self.ret)
        }
    }

    /// Explicit naming exceptions belong here, with a reason for each entry.
    ///
    /// There are currently no fixture naming exceptions. Keeping this table
    /// explicit makes a future exception reviewable instead of hiding it in a
    /// fuzzy name conversion.
    const NAMING_ALLOWLIST: &[(&str, &str)] = &[];

    /// The host-facing example, not a smoke fixture: it keeps `Quickstart.main`
    /// beside its declarations, so the split checks below skip it.
    const QUICKSTART_EXAMPLE: &str = "quickstart";

    fn collect_fixture_files(dir: &Path, out: &mut Vec<PathBuf>) {
        let Ok(entries) = fs::read_dir(dir) else {
            return;
        };
        for entry in entries.flatten() {
            let path = entry.path();
            if path.is_dir() {
                collect_fixture_files(&path, out);
            } else if path.file_name().and_then(|name| name.to_str()) == Some("MPSNative.java") {
                out.push(path);
            }
        }
    }

    /// The scenario name, i.e. the first path component below `java_root`.
    fn scenario_of(java_root: &Path, path: &Path) -> String {
        path.strip_prefix(java_root)
            .ok()
            .and_then(|rel| rel.components().next())
            .map(|part| part.as_os_str().to_string_lossy().into_owned())
            .unwrap_or_else(|| path.display().to_string())
    }

    /// The sorted declaration halves of the nine smoke fixtures.
    ///
    /// [`QUICKSTART_EXAMPLE`] is filtered out here rather than excluded in
    /// [`collect_fixture_files`]: the walk stays a plain "every `MPSNative.java`
    /// below `java_root`" so a quickstart that vanished would still be a failure
    /// of its own test, and the two fixture tests keep asserting the same nine.
    fn fixture_declaration_files(java_root: &Path) -> Vec<PathBuf> {
        let mut files = Vec::new();
        collect_fixture_files(java_root, &mut files);
        files.retain(|path| scenario_of(java_root, path) != QUICKSTART_EXAMPLE);
        files.sort();
        files
    }

    /// Read one half of a scenario, treating "missing" and "empty" as failures
    /// with the same weight as a wrong signature: a guard that skips an absent
    /// file would report green over nothing at all.
    fn read_half(path: &Path, scenario: &str, half: &str) -> Result<String, String> {
        let source = fs::read_to_string(path).map_err(|error| {
            format!(
                "{scenario}: the {half} half is missing or unreadable ({}): {error}",
                path.display()
            )
        })?;
        if source.trim().is_empty() {
            return Err(format!(
                "{scenario}: the {half} half ({}) is empty",
                path.display()
            ));
        }
        Ok(source)
    }

    /// The Java spelling of a type, or `None` if the fixture uses a type this
    /// guard has no mapping for. Whitespace is removed so `byte []` and `byte[]`
    /// are one type.
    ///
    /// `Object` is the one reference type the fixtures declare: the
    /// event-listener setters take the listener as an `Object` (that is,
    /// `java.lang.Object`), and the generator emits the same simple name for
    /// the `Object` kind (see `rust_to_java` in `gen_java_natives`). It is
    /// listed exactly, like the primitives - this table is a whitelist, not a
    /// fuzzy match.
    fn java_type(ty: &str) -> Option<String> {
        let compact = ty.split_whitespace().collect::<String>();
        match compact.as_str() {
            "long"
            | "boolean"
            | "double"
            | "int"
            | "void"
            | "String"
            | "Object"
            | "java.nio.ByteBuffer"
            | "byte[]"
            | "double[]"
            | "long[]"
            | "boolean[]" => Some(compact),
            _ => None,
        }
    }

    fn parse_java_methods(source: &str, path: &Path) -> Vec<Method> {
        let marker = "public static native ";
        let mut methods = Vec::new();
        let mut cursor = 0;
        while let Some(relative) = source[cursor..].find(marker) {
            let start = cursor + relative + marker.len();
            let end = source[start..]
                .find(';')
                .map(|offset| start + offset)
                .unwrap_or_else(|| panic!("unterminated native declaration in {}", path.display()));
            let declaration = source[start..end].trim();
            let open = declaration.find('(').unwrap_or_else(|| {
                panic!(
                    "native declaration has no parameter list in {}",
                    path.display()
                )
            });
            let close = declaration.rfind(')').unwrap_or_else(|| {
                panic!(
                    "native declaration has no closing parenthesis in {}",
                    path.display()
                )
            });
            let head = declaration[..open].split_whitespace().collect::<Vec<_>>();
            assert_eq!(
                head.len(),
                2,
                "unexpected native declaration `{declaration}` in {}",
                path.display()
            );
            let ret = java_type(head[0]).unwrap_or_else(|| {
                panic!(
                    "unsupported Java return type `{}` in {}",
                    head[0],
                    path.display()
                )
            });
            let name = head[1].to_string();
            let args = declaration[open + 1..close]
                .split(',')
                .filter_map(|arg| {
                    let ty = arg.split_whitespace().next().unwrap_or("");
                    if ty.is_empty() {
                        None
                    } else {
                        Some(java_type(ty).unwrap_or_else(|| {
                            panic!(
                                "unsupported Java argument type `{ty}` in {}",
                                path.display()
                            )
                        }))
                    }
                })
                .collect();
            methods.push(Method { name, ret, args });
            cursor = end + 1;
        }
        methods
    }

    /// Scan the production JNI tree and reject parser gaps, unregistered
    /// literal exports and same-owner duplicate names.
    fn canonical_scan() -> gen_java_natives::Scan {
        let jni_src = project_root().join("crates/mps-jni/src");
        let scan = gen_java_natives::scan(&jni_src);

        assert!(
            scan.unparsed.is_empty(),
            "the canonical JNI scanner rejected {} item(s) in {}:\n{}",
            scan.unparsed.len(),
            jni_src.display(),
            scan.unparsed
                .iter()
                .map(|entry| format!("  - {entry}"))
                .collect::<Vec<_>>()
                .join("\n")
        );
        assert!(
            scan.declarations.len() > 800,
            "the canonical JNI list unexpectedly holds only {} declarations",
            scan.declarations.len()
        );
        let duplicates = scan.duplicate_names();
        assert!(
            duplicates.is_empty(),
            "mps-jni declares the same Java method twice: {duplicates:?}"
        );

        scan
    }

    /// The `MPSNative` declaration list, keyed by method name. Other Java
    /// owners have separate JNI symbols and must not overwrite these entries.
    fn canonical_declarations() -> BTreeMap<String, gen_java_natives::NativeDecl> {
        canonical_scan()
            .declarations
            .into_iter()
            .filter(|declaration| declaration.owner == gen_java_natives::JavaOwner::MpsNative)
            .map(|declaration| (declaration.name.clone(), declaration))
            .collect()
    }

    /// One declaration half against the canonical export list.
    ///
    /// Returns the failure lines instead of panicking so a single run reports every
    /// drifted declaration: a name no macro exports, a signature that no longer
    /// matches its export, and a name declared twice (a duplicate is how a stale
    /// signature survives a manual edit). An empty declaration block is a panic,
    /// not a failure line, because it would make every per-method check vacuous.
    fn compare_declarations(
        scenario: &str,
        path: &Path,
        source: &str,
        canonical: &BTreeMap<String, gen_java_natives::NativeDecl>,
    ) -> Vec<String> {
        let mut failures = Vec::new();
        let methods = parse_java_methods(source, path);

        assert!(
            !methods.is_empty(),
            "{scenario}: {} declares no `public static native` method at all",
            path.display()
        );

        let mut seen: BTreeMap<&str, usize> = BTreeMap::new();
        for method in &methods {
            *seen.entry(method.name.as_str()).or_insert(0) += 1;
        }
        for (name, count) in seen {
            if count > 1 {
                failures.push(format!(
                    "{scenario}: declares `{name}` {count} times, so a stale signature \
                     can survive next to the current one"
                ));
            }
        }

        for method in &methods {
            let Some(export) = canonical.get(&method.name) else {
                if !NAMING_ALLOWLIST
                    .iter()
                    .any(|(name, _)| *name == method.name)
                {
                    failures.push(format!(
                        "{scenario}: declares `{}`, which no macro invocation or \
                         hand-written export ledger entry exports",
                        method.signature()
                    ));
                }
                continue;
            };
            let export_args = export
                .args
                .iter()
                .map(|(ty, _)| ty.clone())
                .collect::<Vec<_>>();
            if export.ret != method.ret || export_args != method.args {
                failures.push(format!(
                    "{scenario}: `{}` is declared as {}, but mps-jni exports {}",
                    method.name,
                    method.signature(),
                    export.signature()
                ));
            }
        }

        failures
    }

    /// Every `public static native` in the nine declaration halves must be
    /// exactly the declaration its Rust macro expands to.
    ///
    /// "Exactly" is the signature: same return type, same argument types in the
    /// same order. Parameter *names* are not compared — a fixture may call its
    /// parameter `arg0` — but a widened, narrowed or reordered parameter list
    /// fails here, which is the drift this guard exists for.
    #[test]
    fn every_fixture_native_matches_the_canonical_export_list() {
        let canonical = canonical_declarations();

        let java_root = project_root().join("crates/mps-test/java");
        let files = fixture_declaration_files(&java_root);
        assert_eq!(
            files.len(),
            9,
            "expected the nine MPSNative.java declaration halves (the quickstart \
             example is checked by its own test)"
        );

        let mut failures = Vec::new();
        for path in &files {
            let scenario = scenario_of(&java_root, path);
            let source = match read_half(path, &scenario, "declaration") {
                Ok(source) => source,
                Err(message) => {
                    failures.push(message);
                    continue;
                }
            };
            failures.extend(compare_declarations(&scenario, path, &source, &canonical));
        }

        assert!(
            failures.is_empty(),
            "JNI fixture/export drift:\n{}",
            failures.join("\n")
        );
    }

    /// The quickstart example the READMEs tell a host to copy declares only
    /// natives the engine exports, with the canonical signature.
    ///
    /// It is deliberately not one of the nine fixtures and is skipped by the split
    /// checks: it is a two-command walkthrough (`javac` / `java`, no Maven or
    /// Gradle) with its program in `Quickstart.java`, so the "declarations half
    /// plus `MPSTest.java`" shape does not apply. The risk is the same, though: an
    /// example's declaration copy is what a reader trusts, and it is the copy that
    /// silently rots when the ABI moves. This test is that half of the guard.
    #[test]
    fn quickstart_declarations_match_the_canonical_export_list() {
        let canonical = canonical_declarations();

        let example = project_root()
            .join("crates/mps-test/java")
            .join(QUICKSTART_EXAMPLE);
        let declarations = example
            .join("org")
            .join("polaris2023")
            .join("mps")
            .join("MPSNative.java");
        let source = read_half(&declarations, QUICKSTART_EXAMPLE, "declaration")
            .unwrap_or_else(|message| panic!("{message}"));

        let mut failures =
            compare_declarations(QUICKSTART_EXAMPLE, &declarations, &source, &canonical);

        // The copy-paste commands in both READMEs start the example through
        // `org.polaris2023.mps.Quickstart`, so the program half must keep that
        // entry point.
        let program = example
            .join("org")
            .join("polaris2023")
            .join("mps")
            .join("Quickstart.java");
        match read_half(&program, QUICKSTART_EXAMPLE, "program") {
            Ok(program_source) => {
                if !program_source.contains("public static void main(") {
                    failures.push(format!(
                        "{QUICKSTART_EXAMPLE}: {} declares no `public static void main`, so \
                         the README command has no entry point to run",
                        program.display()
                    ));
                }
            }
            Err(message) => failures.push(message),
        }

        assert!(
            failures.is_empty(),
            "quickstart/export drift:\n{}",
            failures.join("\n")
        );
    }

    /// Every ledger entry reaches exactly its Java owner's canonical source.
    /// The expected declarations come from the ledger itself, not a second
    /// test-side symbol/signature table.
    #[test]
    fn hand_written_exports_reach_their_canonical_java_sources() {
        use gen_java_natives::JavaOwner;

        let scan = canonical_scan();
        let ledger = gen_java_natives::hand_written_declarations();
        assert!(
            !ledger.is_empty(),
            "the hand-written ledger must not be empty"
        );

        for owner in [JavaOwner::MpsNative, JavaOwner::RapierConnect] {
            let source = gen_java_natives::canonical_source_for(&scan, owner);
            let methods = parse_java_methods(&source, Path::new("canonical.java"));
            for declaration in ledger.iter().filter(|entry| entry.owner == owner) {
                assert!(
                    scan.declarations.contains(declaration),
                    "the real scan dropped hand-written declaration {}",
                    declaration.signature()
                );
                let expected = Method {
                    name: declaration.name.clone(),
                    ret: declaration.ret.clone(),
                    args: declaration.args.iter().map(|(ty, _)| ty.clone()).collect(),
                };
                assert!(
                    methods.contains(&expected),
                    "the canonical source for {owner:?} dropped {}",
                    declaration.signature()
                );
            }
        }
    }

    /// An in-memory parser negative must see only its own macro declarations,
    /// even when it also contains a literal export known to the real ledger.
    #[test]
    fn in_memory_scan_does_not_inject_hand_written_declarations() {
        let scan = gen_java_natives::scan_text(
            r#"
(@ty void) => { () };
jni!(void memoryOnly() { });
#[unsafe(export_name="Java_org_polaris2023_mps_MPSNative_abiLastErrorMessage")]
pub extern "system" fn abiLastErrorMessage() {}
"#,
        );

        assert!(scan.unparsed.is_empty(), "{:?}", scan.unparsed);
        assert_eq!(scan.declarations.len(), 1);
        assert_eq!(scan.declarations[0].name, "memoryOnly");
        assert_eq!(
            scan.declarations[0].owner,
            gen_java_natives::JavaOwner::MpsNative
        );
    }

    /// A fifth literal export cannot bypass the canonical/link/type guards by
    /// omitting a ledger entry. The scanner reports its symbol and source line.
    #[test]
    fn unregistered_literal_jni_export_is_rejected() {
        const SYMBOL: &str = "Java_org_polaris2023_mps_MPSNative_unregisteredFifth";
        let scan = gen_java_natives::scan_text(&format!(
            "#[unsafe(export_name=\"{SYMBOL}\")]\n\
             pub extern \"system\" fn unregisteredFifth() {{}}\n"
        ));

        assert!(scan.declarations.is_empty());
        assert_eq!(scan.unparsed.len(), 1, "{:?}", scan.unparsed);
        assert_eq!(scan.unparsed[0].location, "<memory>:1");
        assert_eq!(scan.unparsed[0].name, SYMBOL);
        assert!(scan.unparsed[0].reason.contains("not registered"));
    }

    /// JNI short names are scoped by Java class. A cross-owner name is legal;
    /// repeating that name on either individual owner is still a hard failure.
    #[test]
    fn duplicate_names_are_scoped_to_their_java_owner() {
        use gen_java_natives::{JavaOwner, NativeDecl, Scan};

        fn declaration(owner: JavaOwner) -> NativeDecl {
            NativeDecl {
                owner,
                ret: "void".to_string(),
                name: "sharedName".to_string(),
                args: Vec::new(),
            }
        }

        let mut scan = Scan::default();
        scan.declarations.push(declaration(JavaOwner::MpsNative));
        scan.declarations
            .push(declaration(JavaOwner::RapierConnect));
        assert!(scan.duplicate_names().is_empty());

        scan.declarations.push(declaration(JavaOwner::MpsNative));
        assert_eq!(
            scan.duplicate_names(),
            vec![(JavaOwner::MpsNative, "sharedName".to_string())]
        );
    }

    /// The diagnostics entries added this round must be Java-visible under
    /// exactly the names the C exports answer to, with a signature a fixture can
    /// declare.
    ///
    /// This pins the two failures the drift guard above cannot see:
    ///
    /// - a C export that never reached the macro surface — its Java name is
    ///   simply absent from the canonical list, which is what "C-ABI only" looks
    ///   like from Java;
    /// - a signature the fixture could not declare, e.g. a `u32` counter sent
    ///   back as a `long`, or a missing out-parameter.
    ///
    /// Each pair names the C symbol it forwards to, and the address of that
    /// symbol is taken in the table below: a renamed or removed C export stops
    /// this test from **linking**, which is the only half of the pair a pure
    /// text scan cannot prove.
    #[test]
    fn diagnostics_entries_answer_to_their_c_export_names() {
        use mps_core::rapier::{ingress, mirror, world};

        // (Java name, Java return type, Java argument types, C export)
        let entries: [(&str, &str, &[&str], *const ()); 5] = [
            (
                "worldMirrorStats",
                "int",
                &["long", "long"],
                mirror::world_mirror_stats as *const (),
            ),
            (
                "worldIngressStats",
                "int",
                &["long", "long"],
                ingress::world_ingress_stats as *const (),
            ),
            (
                "worldIngressPending",
                "int",
                &["long"],
                ingress::world_ingress_pending as *const (),
            ),
            (
                "worldArenaRejectedCommands",
                "int",
                &["long"],
                world::world_get_shared_arena_rejected_commands as *const (),
            ),
            (
                "cosmosAbiVersion",
                "int",
                &[],
                mps_cosmos::ffi::cosmos_abi_version as *const (),
            ),
        ];

        let canonical = canonical_declarations();
        for (name, ret, args, export) in entries {
            let declaration = canonical.get(name).unwrap_or_else(|| {
                panic!(
                    "`{name}` has no `jni!` / `jni_e_c` / `jni_space!` invocation, so the \
                     Java surface cannot see it"
                )
            });
            assert_eq!(declaration.ret, ret, "`{name}` must return `{ret}`");
            let declared = declaration
                .args
                .iter()
                .map(|(ty, _)| ty.as_str())
                .collect::<Vec<_>>();
            assert_eq!(
                declared, args,
                "`{name}` declares {declared:?} but a fixture written against this binding \
                 would take {args:?}"
            );
            assert!(
                !export.is_null(),
                "`{name}` must forward to a C export that still links"
            );
        }
    }

    /// The three event-listener setters take a Java **reference** parameter, the
    /// only kind in the canonical list that is neither a primitive nor an array.
    ///
    /// They used to be hand-written `extern "system"` exports with an explicit
    /// `export_name`, which the generator could not see: the fixture held the
    /// `MpsEventListener` interface but could not declare the natives that accept
    /// it. They are now `jni_e_c!` invocations whose `Object` parameter resolves
    /// through the `@ty` table in `macros.rs`, so the scanner reports them like
    /// any other entry.
    ///
    /// This pins the generated signature, so a parameter that silently degrades
    /// to `long` (a handle), disappears, or comes back with a different return
    /// type fails here rather than only in the fixture comparison - which would
    /// also fail, but with a message that blames the fixture.
    #[test]
    fn event_listener_entries_reach_the_java_generator_as_object_parameters() {
        let canonical = canonical_declarations();

        // (Java name, Java return type, Java argument types in order)
        let entries: [(&str, &str, &[&str]); 3] = [
            ("worldSetCollisionListener", "boolean", &["long", "Object"]),
            (
                "worldSetContactForceListener",
                "boolean",
                &["long", "Object"],
            ),
            ("worldClearEventListeners", "boolean", &["long"]),
        ];

        for (name, ret, args) in entries {
            let declaration = canonical.get(name).unwrap_or_else(|| {
                panic!(
                    "`{name}` has no `jni!` / `jni_e_c` / `jni_space!` invocation, so neither \
                     the Java generator nor the fixture guard can see it"
                )
            });
            assert_eq!(declaration.ret, ret, "`{name}` must return `{ret}`");
            let declared = declaration
                .args
                .iter()
                .map(|(ty, _)| ty.as_str())
                .collect::<Vec<_>>();
            assert_eq!(
                declared, args,
                "`{name}` takes {declared:?} in the canonical list, but its Java declaration \
                 takes {args:?}"
            );
        }
    }

    /// The split is part of the contract, not a file-layout preference: the
    /// declarations file now contains nothing but declarations, which is what
    /// lets the signature comparison above be exact instead of "the program
    /// happens to also live here".
    ///
    /// Two facts are structural and are checked here:
    ///
    /// - every scenario has an `MPSTest.java` that declares a
    ///   `public static void main` (the entry point a host runs is
    ///   `org.polaris2023.mps.MPSTest`);
    /// - every `MPSNative.java` declares at least one native and declares no
    ///   `main` (the program must not drift back into the declarations file).
    ///
    /// A missing or empty half is reported as a failure, never skipped. The
    /// quickstart example is not one of these scenarios — it has no `MPSTest.java`
    /// and is filtered out by [`fixture_declaration_files`]; its own test checks
    /// the two files it does have.
    #[test]
    fn every_scenario_splits_its_program_from_its_declarations() {
        let java_root = project_root().join("crates/mps-test/java");
        let files = fixture_declaration_files(&java_root);
        assert_eq!(
            files.len(),
            9,
            "expected the nine MPSNative.java declaration halves under {} (the quickstart \
             example is checked by its own test)",
            java_root.display()
        );

        let mut failures = Vec::new();
        for path in &files {
            let scenario = scenario_of(&java_root, path);
            let program = path.with_file_name("MPSTest.java");

            match read_half(path, &scenario, "declaration") {
                Ok(source) => {
                    if parse_java_methods(&source, path).is_empty() {
                        failures.push(format!(
                            "{scenario}: {} declares no `public static native` method, so there \
                             is nothing to compare against the export list",
                            path.display()
                        ));
                    }
                    if source.contains("void main(") {
                        failures.push(format!(
                            "{scenario}: {} declares a `main`, so the scenario program is still \
                             mixed into the declaration half",
                            path.display()
                        ));
                    }
                }
                Err(message) => failures.push(message),
            }

            match read_half(&program, &scenario, "program") {
                Ok(source) => {
                    if !source.contains("public static void main(") {
                        failures.push(format!(
                            "{scenario}: {} declares no `public static void main`, so the \
                             scenario has no entry point to run",
                            program.display()
                        ));
                    }
                }
                Err(message) => failures.push(message),
            }
        }

        assert!(
            failures.is_empty(),
            "JNI fixture split is incomplete:\n{}",
            failures.join("\n")
        );
    }
}
