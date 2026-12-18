# mps-bindgen-macro — the Java markers

**Index** [agent-map.md](../../agent-map.md) · **category** tooling · **neighbours** [xtask](xtask.md), [mps-jni](../host/mps-jni.md)

**Owns** the inert attribute macros `#[java_struct]`, `#[java_enum]`, `#[java_field]`. They generate
no runtime code; `xtask gen-java` scans the *source text* for them and emits Java value classes. 0.3k
lines, `publish = false`.

**Entry** [lib.rs](../../../crates/mps-bindgen-macro/src/lib.rs).

## Don't break

- **Staying inert is the contract.** The macro must not change a type's layout, derive anything, or
  emit code — the same source is compiled into `cdylib`s and read by a text scanner.
- The marker must remain plain ASCII so `gen-java`'s scan keeps working.

## Prove it

`cargo run -p xtask -- gen-java` then the `javagen` step of `xtask verify` (it compiles the result with
`javac`) — see [gate](../contracts/gate.md).

## Change it

1. A new annotation → teach [gen_java.rs](../../../crates/xtask/src/gen_java.rs) and the JNI declaration
   generator in the same change.
2. Keep the macro's expansion empty.
