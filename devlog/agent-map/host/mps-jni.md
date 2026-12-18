# mps-jni — the JVM cdylib

**Index** [agent-map.md](../../agent-map.md) · **neighbours** [mps-ffm](mps-ffm.md), [mps-core](../core/mps-core.md), [mps-cosmos](../cosmos/mps-cosmos.md)

**Owns** the library a JVM loads (`[lib] name = "mps"`, i.e. `libmps` / `mps.dll`): 940 entries, 149
files, no physics logic. It links `mps-core`, `mps-cosmos`, `mps-ffm` and `mps-formula` and turns
`long` handles into Rust values and back.

**Entry** [lib.rs](../../../crates/mps-jni/src/lib.rs). Entries are written with three macros
([macros.rs](../../../crates/mps-jni/src/macros.rs)): `jni!`, `jni_e_c!`, `jni_space!`.

## Where things are

| topic | path |
| --- | --- |
| the JVM-facing trees | [rapier/](../../../crates/mps-jni/src/rapier), [cosmos/](../../../crates/mps-jni/src/cosmos) |
| access-mode probe (`modesEnabled`, availability) | [modes.rs](../../../crates/mps-jni/src/modes.rs) |
| argument conversion, handle resolution | [helper.rs](../../../crates/mps-jni/src/helper.rs), [prelude.rs](../../../crates/mps-jni/src/prelude.rs) |
| ABI readback and diagnostics | [abi/](../../../crates/mps-jni/src/abi) |
| the anvilkit bridge (feature) | `anvilkit/` |

**Two placement rules**, both written in `lib.rs`: the module the entry calls decides the **domain**
(`cosmos/`, or `rapier/<domain>.rs`); the first verb of the Java name decides the **purpose** —
`Create`/`Build`/`Insert` → `lifecycle`, `Set`/`Get`/`Is` → `state`, `Step`/`Apply` → `simulate`,
`Ray`/`Cast`/`Project` → `query`, `Read`/`Copy`/`Snapshot` → `readback`, `Event`/`Sensor` → `events`,
`LastError`/`Version` → `diagnostics`.

## Don't break

- The exported symbol is `Java_org_polaris2023_mps_MPSNative_<method>`, so the Java class must be
  exactly `org.polaris2023.mps.MPSNative`. A wrong package only fails at run time.
- Every `extern "system"` body needs `ffi_guard`, or must open straight into one of the three macros
  (their bodies are asserted separately).
- **`grep 'extern "system" fn'` finds 7 lines, not 940** — the surface is macro-generated. Never size
  it from that grep; read the generated `native` list.
- Java declarations and value classes are generated. Do not hand-write either.

## Prove it

`crates/mps-test/src/jni/` plus the Java fixtures under
[crates/mps-test/java](../../../crates/mps-test/java) — one folder per scenario, `MPSNative.java` for
the declarations and `MPSTest.java` for the program.

## Change it

1. Write the entry with `jni!` in the file the two rules above select.
2. Resolve handles through `helper.rs` (never cast a `long` directly) and null-guard by-value pointers.
3. Generate the declaration: `cargo run -p xtask -- gen-java-natives`.
4. Add a mirror test in `mps-test/src/jni/` and, for a new scenario, a fixture folder.
5. Run `cargo run -p xtask -- verify` (`javagen` and the JNI signature guard are the steps that catch
   drift).
