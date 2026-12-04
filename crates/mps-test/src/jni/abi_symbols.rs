//! Guard: every symbol the published C headers declare must exist in the
//! default build.
//!
//! `rigid_body.h` and `cosmos.h` are generated from source *text*, so cbindgen
//! emits `#[cfg(feature = "...")]` entry points even when that feature is off.
//! A host reading the header then believes it can call something the library
//! does not contain, and only finds out when it loads the library — a link or
//! load failure with no connection to the code it wrote.
//!
//! `build.rs` turns every declared name into an `extern "C"` reference, so the
//! linker proves the claim: a name compiled out of the default build fails the
//! link with its own name in the error, which is the information `nm` would
//! have reported. This avoids depending on a symbol dumper (`dumpbin` on
//! Windows, `nm` on ELF, `nm -gU` on Mach-O), none of which is guaranteed to
//! be installed.
//!
//! Feature-gated names are skipped and listed in `GATED`; that allowlist is
//! itself asserted against the headers so it cannot go stale.

include!(concat!(env!("OUT_DIR"), "/abi_symbols.rs"));

#[cfg(test)]
mod tests {
    use super::{GATED, LINKABLE_COUNT, abi_symbol_addresses};

    /// The table *is* the guard: if any declared symbol had been compiled out,
    /// this test would not link. The assertions here keep the array alive and
    /// catch a broken header path, which would otherwise parse zero names and
    /// pass silently.
    #[test]
    fn every_header_declared_symbol_links() {
        let addresses = abi_symbol_addresses();
        let linked = addresses.len();
        assert_eq!(
            linked, LINKABLE_COUNT,
            "generated symbol table size drifted from its own count"
        );
        assert!(
            linked > 1000,
            "only {linked} header symbols were parsed — check the header paths in \
             crates/mps-test/build.rs"
        );
        assert!(
            addresses.iter().all(|address| *address != 0),
            "a declared symbol resolved to a null address"
        );
    }

    /// `GATED` lists ABI promises that only hold when a feature is enabled. If a
    /// name stops being declared, the entry must go, otherwise the list slowly
    /// becomes a place to park real failures.
    #[test]
    fn gated_allowlist_has_no_stale_entries() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
        let mut headers = String::new();
        for header in [
            "mps-core/include/rigid_body.h",
            "mps-cosmos/include/cosmos.h",
        ] {
            headers.push_str(
                &std::fs::read_to_string(root.join(header))
                    .unwrap_or_else(|err| panic!("cannot read {header}: {err}")),
            );
        }
        for name in GATED {
            assert!(
                headers.contains(name),
                "`{name}` is in the GATED allowlist but no header declares it"
            );
        }
    }
}
