# mps-web — the documentation site

**Index** [agent-map.md](../../agent-map.md) · **neighbours** [mps-test](../test/mps-test.md), [xtask](../tooling/xtask.md)

**Owns** the published site: Dioxus 0.7 fullstack SSR, zh-CN and en, the page modules under
`pages/` (including the classic experiment group). It is a reader of `mps-formula` and of the
generated metrics — it owns no physics.

**Entry** [lib.rs](../../../crates/mps-web/src/lib.rs).

## Where things are

| topic | path |
| --- | --- |
| one module per page | [pages/](../../../crates/mps-web/src/pages) |
| layout, nav, CSS | [layouts/mod.rs](../../../crates/mps-web/src/layouts/mod.rs) |
| translations | `src/i18n/locales/` ([en.ftl](../../../crates/mps-web/src/i18n/locales/en.ftl), `zh-CN.ftl`) |
| every number the site shows | [metrics.rs](../../../crates/mps-web/src/metrics.rs) — **generated** |

## Don't break

- **Two locales, one string key.** A new key goes into both `.ftl` files; `web-audit` fails on parity,
  unused keys, missing placeholder bindings.
- **In-page anchors and nav ids** are checked too: renaming a section breaks the audit.
- A number on the site comes from `metrics.rs`. Never type one into a page.

## Prove it

`cargo run -p xtask -- web-audit` (9 checks, in process) and `crates/mps-test/src/web/`.

## Change it

1. Add or edit a page module under `pages/`, wire it into `pages/mod.rs` and the nav.
2. Add both locale strings.
3. If the page shows a count, read it from `metrics.rs` (regenerate with `dump-metrics`).
4. `cargo run -p xtask -- web-audit`, then the gate.
