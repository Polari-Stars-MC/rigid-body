# Traps — things that look wrong but are deliberate

**Index** [agent-map.md](../../agent-map.md) · each crate page lists its own traps; these are the ones
that bite across the repository.

1. **`cargo fmt --all` is forbidden.** It reflows the vendored `rapier/` against the fork's own
   baseline. Format workspace members only.
2. **`panic = "abort"` breaks every FFI boundary** in the stack ([cross-crate](cross-crate.md)).
3. **`#[cfg(test)]` in a source crate is a guard failure** — including "one assertion while passing
   by". Tests live in [mps-test](../test/mps-test.md).
4. **Renaming a source module without the mirror** fails twice: a dangling `mod`, or silent coverage
   loss caught by `verify_module_mirror`.
5. **The README's prose can lag** (member count, step table); its scale table is generated. Trust
   [Cargo.toml](../../../Cargo.toml) and [verify.rs](../../../crates/xtask/src/verify.rs).
6. **Code comments still name retired `docs/**` pages.** They are history; `devlog/` is the live
   documentation root.
7. **`grep 'extern "system" fn'` undercounts the JNI surface by two orders of magnitude** — 7 lines vs
   940 entries ([mps-jni](../host/mps-jni.md)).
8. **Header types are opt-in.** A new type not in `[export] include` never reaches a C host, and no
   gate step will tell you ([mps-core](../core/mps-core.md)).
9. **Root-frame numbers are not physics.** `translation`, the pose mirror and `recenter` are for hosts
   and the arena; feeding them to a force law reintroduces the 1e26 m ulp problem
   ([mps-cosmos](../cosmos/mps-cosmos.md)).
10. **A limitation is often a decision.** Rotating frames nest one level, cosmos has no colliders,
    cross-frame contacts are inert, tides are spin-only. Read
    [cosmos-frame-capabilities.md](../../cosmos-frame-capabilities.md) and [POA.md](../../POA.md)
    before "fixing" one.
11. **Two descriptor symbols, one arena.** `mps_arena_mode_descriptor_v1` and
    `mps_unsafe_mode_descriptor_v1` are separate so both libraries can link into one host
    ([mps-mode-abi](../arena/mps-mode-abi.md)).
12. **`ARENA_VERSION` collides across headers** — `cosmos.h` spells it `COSMOS_ARENA_VERSION`
    ([mps-arena](../arena/mps-arena.md)).
13. **Arena layout versions are not the command protocol version**: core v7, cosmos v5, command
    protocol 3 for both.
14. **File and directory names are part of the guard rules.** A page under `devlog/` must be
    reachable from [main.md](../../main.md); a new crate page must be linked from
    [agent-map.md](../../agent-map.md).
