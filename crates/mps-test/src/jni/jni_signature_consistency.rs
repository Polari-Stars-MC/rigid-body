//! Static JNI signature guard for the six Java smoke fixtures.
//!
//! The guard intentionally compares only exact method names and the small DSL
//! type vocabulary used by `mps-jni/src/**`. It does not infer relationships
//! from prefixes or camel-case fragments, because that would turn unrelated
//! APIs into false positives.

#[cfg(test)]
mod tests {
    use std::fs;
    use std::path::{Path, PathBuf};

    #[derive(Debug, Clone, PartialEq, Eq)]
    struct Method {
        name: String,
        ret: String,
        args: Vec<String>,
    }

    /// Explicit naming exceptions belong here, with a reason for each entry.
    ///
    /// There are currently no fixture naming exceptions. Keeping this table
    /// explicit makes a future exception reviewable instead of hiding it in a
    /// fuzzy name conversion.
    const NAMING_ALLOWLIST: &[(&str, &str)] = &[];

    fn project_root() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .and_then(Path::parent)
            .expect("mps-test has crates/ and project-root parents")
            .to_path_buf()
    }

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

    /// Collect every `*.rs` file of the JNI crate, sorted for a stable order.
    ///
    /// The surface is split over `crates/mps-jni/src/<crate>/<purpose>/<domain>.rs`,
    /// so the signature scan has to read the whole tree instead of one file.
    fn collect_jni_sources(dir: &Path, out: &mut Vec<PathBuf>) {
        let Ok(entries) = fs::read_dir(dir) else {
            return;
        };
        for entry in entries.flatten() {
            let path = entry.path();
            if path.is_dir() {
                collect_jni_sources(&path, out);
            } else if path.extension().and_then(|ext| ext.to_str()) == Some("rs") {
                out.push(path);
            }
        }
    }

    fn java_type_to_dsl(ty: &str) -> Option<&'static str> {
        match ty.trim() {
            "long" => Some("long"),
            "boolean" => Some("boolean"),
            "byte[]" => Some("byte_array"),
            "double" => Some("double"),
            "int" => Some("int"),
            "void" => Some("void"),
            "double[]" => Some("double_array"),
            "long[]" => Some("long_array"),
            "boolean[]" => Some("bool_array"),
            "String" => Some("String"),
            _ => None,
        }
    }

    fn dsl_type(ty: &str) -> Option<&'static str> {
        match ty.trim() {
            "long" => Some("long"),
            "boolean" => Some("boolean"),
            "byte_array" => Some("byte_array"),
            "double" => Some("double"),
            "int" => Some("int"),
            "void" => Some("void"),
            "double_array" => Some("double_array"),
            "long_array" => Some("long_array"),
            "bool_array" => Some("bool_array"),
            "String" => Some("String"),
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
            let ret = java_type_to_dsl(head[0]).unwrap_or_else(|| {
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
                        Some(
                            java_type_to_dsl(ty)
                                .unwrap_or_else(|| {
                                    panic!(
                                        "unsupported Java argument type `{ty}` in {}",
                                        path.display()
                                    )
                                })
                                .to_string(),
                        )
                    }
                })
                .collect();
            methods.push(Method {
                name,
                ret: ret.to_string(),
                args,
            });
            cursor = end + 1;
        }
        methods
    }

    fn is_ident_byte(byte: u8) -> bool {
        byte.is_ascii_alphanumeric() || byte == b'_'
    }

    fn macro_name_before(source: &[u8], bang: usize) -> Option<String> {
        const ENV_MACRO: &str = "jni_e_c!";
        if bang >= ENV_MACRO.len() && &source[bang - ENV_MACRO.len()..bang] == ENV_MACRO.as_bytes()
        {
            return Some(ENV_MACRO.to_string());
        }
        let mut end = bang;
        while end > 0 && source[end - 1].is_ascii_whitespace() {
            end -= 1;
        }
        let mut start = end;
        while start > 0 && is_ident_byte(source[start - 1]) {
            start -= 1;
        }
        (start != end).then(|| String::from_utf8_lossy(&source[start..end]).into_owned())
    }

    /// Find the matching delimiter while ignoring comments and quoted strings.
    fn matching_paren(source: &[u8], open: usize) -> usize {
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
            if byte == b'/' && source.get(i + 1) == Some(&b'/') {
                line_comment = true;
                i += 2;
                continue;
            }
            if byte == b'/' && source.get(i + 1) == Some(&b'*') {
                block_comment = true;
                i += 2;
                continue;
            }
            if byte == b'"' {
                string = true;
                i += 1;
                continue;
            }
            if byte == b'\'' {
                char_literal = true;
                i += 1;
                continue;
            }
            match byte {
                b'(' => depth += 1,
                b')' => {
                    depth -= 1;
                    if depth == 0 {
                        return i;
                    }
                }
                _ => {}
            }
            i += 1;
        }
        panic!("unbalanced macro invocation in mps-jni/src")
    }

    fn parse_rust_methods(source: &str) -> Vec<Method> {
        let bytes = source.as_bytes();
        let mut methods = Vec::new();
        let mut cursor = 0;
        while let Some((macro_start, macro_name, open)) = {
            let normal = source[cursor..]
                .find("!(")
                .map(|relative| (cursor + relative, None, cursor + relative + 1));
            let env = source[cursor..].find("jni_e_c!(").map(|relative| {
                let start = cursor + relative;
                (
                    start,
                    Some("jni_e_c!".to_string()),
                    start + "jni_e_c!".len(),
                )
            });
            match (normal, env) {
                (Some(left), Some(right)) if left.0 <= right.0 => Some(left),
                (Some(_left), Some(right)) => Some(right),
                (Some(value), None) | (None, Some(value)) => Some(value),
                (None, None) => None,
            }
        } {
            let macro_name = macro_name.or_else(|| macro_name_before(bytes, macro_start));
            let Some(macro_name) = macro_name else {
                cursor = open + 1;
                continue;
            };
            if !matches!(
                macro_name.as_str(),
                "jni" | "jni_e_c" | "jni_space" | "jni_e_c!"
            ) {
                cursor = open + 1;
                continue;
            }
            let close = matching_paren(bytes, open);
            let invocation = &source[open + 1..close];
            let Some(method_open) = invocation.find('(') else {
                cursor = close + 1;
                continue;
            };
            let prefix = invocation[..method_open]
                .split_whitespace()
                .collect::<Vec<_>>();
            if prefix.len() < 2 {
                cursor = close + 1;
                continue;
            }
            let ret = prefix[prefix.len() - 2];
            let name = prefix[prefix.len() - 1];
            if dsl_type(ret).is_none()
                || !name
                    .bytes()
                    .next()
                    .is_some_and(|byte| byte.is_ascii_alphabetic() || byte == b'_')
                || !name.bytes().all(is_ident_byte)
            {
                cursor = close + 1;
                continue;
            }
            let method_close = matching_paren(invocation.as_bytes(), method_open);
            let args = invocation[method_open + 1..method_close]
                .split(',')
                .filter_map(|arg| {
                    let mut fields = arg.split_whitespace();
                    let kind = fields.next()?;
                    if kind == "env" || kind == "class" {
                        return None;
                    }
                    Some(
                        dsl_type(kind)
                            .unwrap_or_else(|| {
                                panic!("unsupported JNI DSL type `{kind}` for {name}")
                            })
                            .to_string(),
                    )
                })
                .collect();
            methods.push(Method {
                name: name.to_string(),
                ret: dsl_type(ret).unwrap().to_string(),
                args,
            });
            cursor = close + 1;
        }
        methods
    }

    #[test]
    fn all_fixture_native_methods_have_exact_jni_exports() {
        let java_root = project_root().join("crates/mps-test/java");
        let mut files = Vec::new();
        collect_fixture_files(&java_root, &mut files);
        files.sort();
        assert_eq!(files.len(), 7, "expected the seven MPSNative.java fixtures");

        let mut jni_sources = Vec::new();
        collect_jni_sources(&project_root().join("crates/mps-jni/src"), &mut jni_sources);
        jni_sources.sort();
        let mut rust_source = String::new();
        for path in &jni_sources {
            rust_source.push_str(&fs::read_to_string(path).expect("read a mps-jni source file"));
            rust_source.push('\n');
        }
        let exports = parse_rust_methods(&rust_source);
        assert!(
            exports.len() > 600,
            "JNI export scan unexpectedly small: {}",
            exports.len()
        );

        let mut failures = Vec::new();
        for path in files {
            for fixture in parse_java_methods(
                &fs::read_to_string(&path).expect("read Java fixture"),
                &path,
            ) {
                let matches: Vec<_> = exports
                    .iter()
                    .filter(|export| export.name == fixture.name)
                    .collect();
                if matches.is_empty() {
                    if !NAMING_ALLOWLIST
                        .iter()
                        .any(|(name, _)| *name == fixture.name)
                    {
                        failures.push(format!(
                            "{}: missing export {}",
                            path.display(),
                            fixture.name
                        ));
                    }
                    continue;
                }
                if !matches.iter().any(|export| **export == fixture) {
                    let expected = format!(
                        "{}({}) -> {}",
                        fixture.name,
                        fixture.args.join(","),
                        fixture.ret
                    );
                    let actual = matches
                        .iter()
                        .map(|export| {
                            format!(
                                "{}({}) -> {}",
                                export.name,
                                export.args.join(","),
                                export.ret
                            )
                        })
                        .collect::<Vec<_>>()
                        .join("; ");
                    failures.push(format!(
                        "{}: signature mismatch: fixture {}, exports {}",
                        path.display(),
                        expected,
                        actual
                    ));
                }
            }
        }
        assert!(
            failures.is_empty(),
            "JNI fixture/export drift:\n{}",
            failures.join("\n")
        );
    }
}
