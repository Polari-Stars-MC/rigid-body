//! Localize the comments inside a code block.
//!
//! A tutorial comment is written as a bracketed token (Chinese half, `|`, English half) inside the code string.
//! `loc` picks one side for the language the page is rendered in, so the code
//! frame shows Chinese comments on the Chinese site and English comments on
//! the English one. A block with no token is returned unchanged.

use dioxus_i18n::prelude::i18n;

const OPEN: char = '⟦';
const CLOSE: char = '⟧';
const SEP: char = '|';

/// Localize every `⟦zh|en⟧` token in `text` for the current page language.
pub fn loc(text: &str) -> String {
    let zh = i18n().language() == "zh-CN";
    localize(text, zh)
}

/// Pick one side of every token: `true` selects the Chinese side.
pub fn localize(text: &str, zh: bool) -> String {
    if !text.contains(OPEN) {
        return text.to_string();
    }
    let mut out = String::with_capacity(text.len());
    let mut rest = text;
    while let Some(start) = rest.find(OPEN) {
        out.push_str(&rest[..start]);
        let after = &rest[start + OPEN.len_utf8()..];
        match after.find(CLOSE) {
            Some(end) => {
                let inner = &after[..end];
                match inner.split_once(SEP) {
                    Some((zh_text, en_text)) => out.push_str(if zh { zh_text } else { en_text }),
                    None => out.push_str(inner),
                }
                rest = &after[end + CLOSE.len_utf8()..];
            }
            None => {
                out.push_str(&rest[start..]);
                rest = "";
            }
        }
    }
    out.push_str(rest);
    out
}
