//! mps-web locale coverage guard. Kept in mps-test so source crates have no inline tests.

#[cfg(test)]
mod tests {
    use std::collections::BTreeSet;
    use std::fs;
    use std::path::Path;

    fn collect_rs_files(dir: &Path, out: &mut Vec<std::path::PathBuf>) {
        let Ok(entries) = fs::read_dir(dir) else {
            return;
        };
        for entry in entries.flatten() {
            let path = entry.path();
            if path.is_dir() {
                collect_rs_files(&path, out);
            } else if path.extension().is_some_and(|e| e == "rs") {
                out.push(path);
            }
        }
    }

    #[test]
    fn every_t_key_exists_in_both_locales() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../mps-web/src");
        let mut files = Vec::new();
        collect_rs_files(&root, &mut files);
        let mut used = BTreeSet::new();
        for file in files {
            let text = fs::read_to_string(file).unwrap();
            let bytes = text.as_bytes();
            let mut i = 0;
            while let Some(pos) = text[i..].find("t!(\"") {
                let abs = i + pos;
                if abs > 0 {
                    let prev = bytes[abs - 1];
                    if prev.is_ascii_alphanumeric() || prev == b'_' {
                        i = abs + 4;
                        continue;
                    }
                }
                let start = abs + 4;
                let Some(len) = bytes[start..].iter().position(|&b| b == b'"') else {
                    break;
                };
                used.insert(text[start..start + len].to_string());
                i = start + len;
            }
        }
        assert!(!used.is_empty());
        for locale in ["zh-CN", "en"] {
            let text = fs::read_to_string(root.join(format!("i18n/locales/{locale}.ftl"))).unwrap();
            let defined: BTreeSet<String> = text
                .lines()
                .filter_map(|line| line.split_once(" = ").map(|(id, _)| id.to_string()))
                .collect();
            let missing: Vec<_> = used.difference(&defined).cloned().collect();
            assert!(missing.is_empty(), "{locale} missing keys: {missing:?}");
        }
    }
}
