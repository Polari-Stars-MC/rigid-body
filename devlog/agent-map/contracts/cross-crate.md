# Cross-crate contracts

**Index** [agent-map.md](../../agent-map.md) · read this only when a change leaves one crate.

## Dependency direction

```text
mps-formula   mps-arena   mps-mode-abi          (no workspace dependencies of their own)
      └───────────┴────────────┬─────────────────┘
                     mps-core │ mps-cosmos
                              │
        mps-jni   mps-ffm   mps-test   mps-web
```

- `mps-cosmos` must **never** depend on `mps-core`.
- `mps-formula` must never touch rapier, handles or an arena.
- The GPU stack ([gpu](../gpu/mps-gpu.md)) is loadable, never a dependency of a shipped library.

## Panics

Every FFI boundary (`extern "C"` and `extern "system"`) has a panic barrier — `ffi_guard`,
`ffi_scalar`, or the GPU/JNI equivalent. So `panic = "unwind"` is a hard constraint at the workspace
root: with `abort`, a Rust panic inside the host JVM is a dead process.

## Errors

- Codes `0..=6`: `ERR_OK`, `ERR_NULL_POINTER`, `ERR_INVALID_ARGUMENT`, `ERR_NOT_FOUND`,
  `ERR_CAPACITY`, `ERR_UNSUPPORTED`, `ERR_INTERNAL`.
- One **thread-local** slot, declared in `mps-formula` and re-declared as local literals in each crate
  so cbindgen emits them as `#define`s.
- The slot is per **cdylib instance**: a JVM that loads several of our libraries has several slots.
  Read `last_error_*` from the library that produced the error.
- Refusals are codes, not plausible numbers: `ERR_UNSUPPORTED`, or a cosmos-specific code such as
  `COSMOS_FRAME_PRECISION_EXHAUSTED`
  ([cosmos-frame-capabilities.md](../../cosmos-frame-capabilities.md)).

## ABI stability

- `ABI_VERSION` is **5** ([mps-ffm](../host/mps-ffm.md)) and covers the whole surface: level ordinals,
  frame depth, arena strides, command protocol.
- Published names and parameters do not change. Extension is additive: new symbols, or `_with`
  variants.
- The generated headers are the authority ([gate](gate.md)); the C declarations are not maintained by
  hand.

## Features

- `arena` is on by default in `mps-core` / `mps-jni` / `mps-ffm`; stripping it keeps the symbols and
  answers `ERR_UNSUPPORTED`.
- `mps-jni` and `mps-test` take `mps-core` / `mps-ffm` with `default-features = false` **on purpose**:
  a new edge that names their defaults re-enables the arena behind a stripped build's back (Cargo
  unifies features across one build).
- Feature-gated exports are published twice ([mps-core](../core/mps-core.md)) and cross-checked by the
  gate.

## The submodule

`rapier/` is a separate workspace (a vendored fork, `git submodule update --init` on a fresh clone).
Never "fix" it from here, and never reformat it (`cargo fmt --all` is forbidden for that reason).

## Counts

One source of truth: [metrics.rs](../../../crates/mps-web/src/metrics.rs), written by
`cargo run -p xtask -- dump-metrics`. Nothing hand-copies a number ([gate](gate.md)).
