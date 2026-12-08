//! Mirror of `mps-mode-abi`: the access-mode bundle contract.
//!
//! The contract is the handshake between the host library and the optional mode
//! libraries, so the tests here fall into two groups:
//!
//! * **`check_descriptor` decides, one code at a time.** Each refusal path is
//!   pinned to the *specific* `DESCRIPTOR_*` code it produces, not to "not OK": a
//!   host that only sees a boolean would report "the mode library is unusable"
//!   for four completely different deployment mistakes (a file that is not a mode
//!   library, a library newer than the host, a library shipped under the wrong
//!   name, a library whose name field was never written).
//! * **The two optional libraries really publish what they claim.** A descriptor
//!   is only worth a contract if the libraries produce it, so `mps-arena` and
//!   `mps-unsafe` are asked for theirs and the answer is run through the same
//!   check the host probe runs.
//!
//! The second half is the reason this module lives under `mode_abi` rather than
//! inside the `arena/` or `unsafe_/` mirrors: a descriptor belongs to the bundle
//! contract, not to the wire format one crate owns, and the cross-library
//! assertion ("both answer with the same shape") has no home in a 1:1 mirror of
//! either crate.

#[cfg(test)]
mod tests {
    use mps_mode_abi::{
        ARENA_DESCRIPTOR_SYMBOL, DESCRIPTOR_ABI_TOO_NEW, DESCRIPTOR_BAD_MAGIC, DESCRIPTOR_BAD_NAME,
        DESCRIPTOR_MODE_MISMATCH, DESCRIPTOR_OK, MODE_ABI_VERSION, MODE_ARENA, MODE_COUNT,
        MODE_SYMBOLS, MODE_UNSAFE, MODES, ModeDescriptor, NAME_CAPACITY, UNSAFE_DESCRIPTOR_SYMBOL,
        check_descriptor, descriptor, descriptor_symbol, read_name, status_text, write_name,
    };

    /// The descriptor `mps-arena` publishes, rebuilt as a value the test owns.
    fn well_formed() -> ModeDescriptor {
        descriptor(MODE_ARENA, 1, MODE_SYMBOLS, "arena")
    }

    #[test]
    fn a_well_formed_descriptor_is_accepted() {
        let value = well_formed();
        assert_eq!(
            check_descriptor(&value, MODE_ARENA),
            DESCRIPTOR_OK,
            "a descriptor built by the contract's own constructor must pass it"
        );
        assert_eq!(value.magic, mps_mode_abi::DESCRIPTOR_MAGIC);
        assert_eq!(value.abi_version, MODE_ABI_VERSION);
        assert_eq!(value.contract_version, 1);
        assert_eq!(value.symbol_count, MODE_SYMBOLS);
        assert_eq!(read_name(&value), "arena");
        assert_eq!(value.flags, 0, "version 1 defines no capability bit");
        assert_eq!(value.reserved, 0);
    }

    #[test]
    fn a_bad_magic_is_refused_with_the_magic_code() {
        let mut value = well_formed();
        // One byte off is enough: the field is compared exactly, not masked.
        value.magic ^= 0x0000_0000_0000_00ff;
        assert_eq!(
            check_descriptor(&value, MODE_ARENA),
            DESCRIPTOR_BAD_MAGIC,
            "a pointer that does not start with MPS_MODE is not a descriptor"
        );
    }

    #[test]
    fn a_newer_abi_version_is_refused_rather_than_reinterpreted() {
        let mut value = well_formed();
        value.abi_version = MODE_ABI_VERSION + 1;
        assert_eq!(
            check_descriptor(&value, MODE_ARENA),
            DESCRIPTOR_ABI_TOO_NEW,
            "a newer library has fields this host may misread, so it is refused"
        );

        // An older one is accepted: every field this version reads existed then.
        value.abi_version = MODE_ABI_VERSION - 1;
        assert_eq!(check_descriptor(&value, MODE_ARENA), DESCRIPTOR_OK);
    }

    #[test]
    fn a_descriptor_for_another_mode_is_refused() {
        let value = descriptor(MODE_UNSAFE, 1, MODE_SYMBOLS, "unsafe");
        assert_eq!(
            check_descriptor(&value, MODE_ARENA),
            DESCRIPTOR_MODE_MISMATCH,
            "an Unsafe descriptor must not satisfy an arena probe"
        );
        assert_eq!(check_descriptor(&value, MODE_UNSAFE), DESCRIPTOR_OK);
    }

    #[test]
    fn an_unterminated_name_is_refused_as_a_bad_name() {
        let mut value = well_formed();
        // Fill every byte: there is no room left for the terminator, so a host
        // reading the field as a C string would run past the descriptor.
        value.name = [b'a'; NAME_CAPACITY];
        assert_eq!(
            check_descriptor(&value, MODE_ARENA),
            DESCRIPTOR_BAD_NAME,
            "a name with no terminator inside its 16 bytes is not readable"
        );

        // An empty name is the other half of the same refusal, and printing the
        // reason is what a deployment reads first.
        value.name = [0; NAME_CAPACITY];
        assert_eq!(check_descriptor(&value, MODE_ARENA), DESCRIPTOR_BAD_NAME);
        assert_eq!(status_text(DESCRIPTOR_BAD_NAME), "bad name");
        assert_eq!(status_text(DESCRIPTOR_OK), "ok");
    }

    #[test]
    fn the_name_helper_terminates_truncates_and_round_trips() {
        let mut value = well_formed();
        write_name(&mut value, "unsafe");
        assert_eq!(read_name(&value), "unsafe");
        assert_eq!(
            value.name[6], 0,
            "the byte after a short name is the terminator"
        );

        // A name that does not fit is truncated to capacity - 1 and still
        // terminated, which keeps the descriptor readable instead of refusing it.
        write_name(&mut value, "a-name-that-is-far-too-long");
        assert_eq!(value.name[NAME_CAPACITY - 1], 0);
        assert_eq!(read_name(&value).len(), NAME_CAPACITY - 1);
    }

    #[test]
    fn the_published_layout_is_pinned() {
        assert_eq!(
            std::mem::size_of::<ModeDescriptor>(),
            48,
            "8 + 4 + 4 + 4 + 4 + 16 + 4 + 4; a new field means a v2 descriptor"
        );
        assert_eq!(NAME_CAPACITY, 16);
        assert_eq!(MODE_COUNT, MODES.len());
        assert_eq!(MODES, [MODE_ARENA, MODE_UNSAFE]);
        assert_eq!(
            mps_mode_abi::DESCRIPTOR_MAGIC,
            u64::from_le_bytes(*b"MPS_MODE"),
            "the magic reads as ASCII in a hex dump"
        );
    }

    /// One symbol per mode, and the table that maps a mode id to it.
    ///
    /// This is the whole point of the per-mode names, so the assertions are the
    /// ones that would fail if somebody went back to a single shared name:
    /// `mps-arena` and `mps-unsafe` are linked into this test binary at once,
    /// which a shared global could not survive (`LNK2005`), and a host that
    /// resolved a name can tell from the name alone which library answered.
    #[test]
    fn the_two_mode_symbols_are_distinct_and_name_their_own_mode() {
        let arena = ARENA_DESCRIPTOR_SYMBOL;
        let unsafe_ = UNSAFE_DESCRIPTOR_SYMBOL;
        assert_ne!(
            arena, unsafe_,
            "two libraries that export one name cannot share a binary"
        );
        assert_eq!(arena, b"mps_arena_mode_descriptor_v1\0");
        assert_eq!(unsafe_, b"mps_unsafe_mode_descriptor_v1\0");

        // Both are `dlsym`-ready: printable ASCII, one trailing NUL, and no
        // interior NUL that would truncate the lookup.
        for symbol in [arena, unsafe_] {
            assert_eq!(
                symbol.last(),
                Some(&0),
                "the trailing NUL is part of the name"
            );
            let text = &symbol[..symbol.len() - 1];
            assert!(
                text.iter().all(|byte| *byte != 0),
                "an interior NUL would cut the name short"
            );
            assert!(text.is_ascii(), "a loader takes a byte string, not text");
        }

        // Neither name can be read as the other: each carries its own mode token
        // and not the other's, so a resolved name is never ambiguous.
        let arena_text = core::str::from_utf8(&arena[..arena.len() - 1]).unwrap();
        let unsafe_text = core::str::from_utf8(&unsafe_[..unsafe_.len() - 1]).unwrap();
        assert!(arena_text.contains("arena"));
        assert!(
            !arena_text.contains("unsafe"),
            "the arena symbol must not mention the other mode"
        );
        assert!(unsafe_text.contains("unsafe"));
        assert!(
            !unsafe_text.contains("arena"),
            "the unsafe symbol must not mention the other mode"
        );

        // `descriptor_symbol` is the one table a host and a mode library read.
        assert_eq!(descriptor_symbol(MODE_ARENA), Some(arena));
        assert_eq!(descriptor_symbol(MODE_UNSAFE), Some(unsafe_));
        assert_eq!(
            descriptor_symbol(0),
            None,
            "0 is not a mode id, so nothing is exported for it"
        );
        assert_eq!(
            descriptor_symbol(999),
            None,
            "a mode id this contract does not define has no v1 symbol"
        );
        for mode in MODES {
            let symbol = descriptor_symbol(mode).expect("every mode id names a symbol");
            assert!(symbol.starts_with(b"mps_") && symbol.ends_with(b"_v1\0"));
        }
    }

    /// The arena library answers the contract's question through its own symbol.
    ///
    /// `mps-arena` exports `mps_arena_mode_descriptor_v1`, reachable in this
    /// binary because `mps-unsafe` exports a differently named symbol: this test
    /// calls the export itself, not a Rust-side twin.
    #[test]
    fn arena_publishes_a_descriptor_the_contract_accepts() {
        let first = mps_arena::mps_arena_mode_descriptor_v1();
        let second = mps_arena::mps_arena_mode_descriptor_v1();
        assert_eq!(
            first, second,
            "the descriptor is a static, so every call answers one address"
        );
        assert!(!first.is_null());
        // SAFETY: the symbol is documented to return a pointer to a `static`
        // descriptor inside the library, which is linked into this test binary.
        let value = unsafe { &*first };
        assert_eq!(check_descriptor(value, MODE_ARENA), DESCRIPTOR_OK);
        assert_eq!(read_name(value), "arena");
        assert_eq!(value.mode, MODE_ARENA);
        assert_eq!(value.contract_version, mps_arena::MODE_CONTRACT_VERSION);
        assert_eq!(value.symbol_count, MODE_SYMBOLS);
        assert_eq!(
            descriptor_symbol(value.mode),
            Some(ARENA_DESCRIPTOR_SYMBOL),
            "the mode the descriptor reports is the mode whose symbol resolved"
        );
        assert_eq!(
            mps_arena::mode_descriptor(),
            first,
            "the Rust accessor and the exported symbol are one address"
        );
        // The other mode's probe must refuse it, or a host could mistake the two.
        assert_eq!(
            check_descriptor(value, MODE_UNSAFE),
            DESCRIPTOR_MODE_MISMATCH
        );
    }

    /// The Unsafe library answers the same question with its own descriptor.
    ///
    /// It is read through `mps_unsafe_mode_descriptor_v1`, the exported symbol:
    /// `mps-test` links both mode crates, which is only possible because the two
    /// export differently named symbols.
    ///
    /// Gated on `unsafe_` because `mps-unsafe` is that feature's crate; the
    /// bundle contract does not own it.
    #[test]
    #[cfg(feature = "unsafe_")]
    fn unsafe_publishes_a_descriptor_the_contract_accepts() {
        let first = mps_unsafe::mps_unsafe_mode_descriptor_v1();
        let second = mps_unsafe::mps_unsafe_mode_descriptor_v1();
        assert_eq!(first, second, "the descriptor is a static");
        assert!(!first.is_null());
        // SAFETY: a pointer to a `static` descriptor in the linked library.
        let value = unsafe { &*first };
        assert_eq!(check_descriptor(value, MODE_UNSAFE), DESCRIPTOR_OK);
        assert_eq!(read_name(value), "unsafe");
        assert_eq!(value.contract_version, mps_unsafe::MODE_CONTRACT_VERSION);
        assert_eq!(value.symbol_count, MODE_SYMBOLS);
        assert_eq!(value.mode, MODE_UNSAFE);
        assert_eq!(
            descriptor_symbol(value.mode),
            Some(UNSAFE_DESCRIPTOR_SYMBOL),
            "the mode the descriptor reports is the mode whose symbol resolved"
        );
        assert_eq!(
            mps_unsafe::mode_descriptor(),
            first,
            "the Rust accessor and the exported symbol are one address"
        );
        assert_eq!(
            check_descriptor(value, MODE_ARENA),
            DESCRIPTOR_MODE_MISMATCH
        );
    }
}
