# Agent map — index

> 中文：这是地图的目录。**先按 crate 检索**（§1），再打开那一页；一页一个 crate，自带"文件在哪 /
> 不能破坏什么 / 怎么验证 / 怎么改"。跨 crate 的三页在表格最后一行，只在需要时看。
>
> One crate, one page. Read this index, open a single page, stop.
>
> 中文版：[agent-map-zh.md](agent-map-zh.md)（同结构；两版不一致时以本页为准）。

---

## 1. Pick a crate

19 workspace members, grouped the way the repository thinks about them.

| category | pages |
| --- | --- |
| formula | [mps-formula](agent-map/formula/mps-formula.md) — pure equations, numbers in / numbers out |
| molecular | [mps-molecular](agent-map/molecular/mps-molecular.md) — particle evolution and rigid-body coupling |
| core | [mps-core](agent-map/core/mps-core.md) — general physics world + `mps_*` C ABI |
| cosmos | [mps-cosmos](agent-map/cosmos/mps-cosmos.md) — space world, frames, domains + `cosmos_*` C ABI |
| arena | [mps-arena](agent-map/arena/mps-arena.md) · [mps-mode-abi](agent-map/arena/mps-mode-abi.md) · [mps-unsafe](agent-map/arena/mps-unsafe.md) — the shared-memory data plane |
| host | [mps-jni](agent-map/host/mps-jni.md) · [mps-ffm](agent-map/host/mps-ffm.md) — the two cdylibs a JVM loads |
| gpu | [mps-gpu-abi](agent-map/gpu/mps-gpu-abi.md) · [mps-gpu](agent-map/gpu/mps-gpu.md) · [mps-vulkan](agent-map/gpu/mps-vulkan.md) · [mps-cann](agent-map/gpu/mps-cann.md) · [mps-emu64](agent-map/gpu/mps-emu64.md) |
| test | [mps-test](agent-map/test/mps-test.md) — the test mirror and the guard suite |
| web | [mps-web](agent-map/web/mps-web.md) — the published documentation site |
| tooling | [xtask](agent-map/tooling/xtask.md) · [mps-build-common](agent-map/tooling/mps-build-common.md) · [mps-bindgen-macro](agent-map/tooling/mps-bindgen-macro.md) |
| contracts | [cross-crate](agent-map/contracts/cross-crate.md) · [gate](agent-map/contracts/gate.md) · [traps](agent-map/contracts/traps.md) — read only when a change leaves one crate |

---

## 2. If you only know the question

| question | page |
| --- | --- |
| an equation, a constant, a celestial table | [mps-formula](agent-map/formula/mps-formula.md) |
| collision response, joints, soft bodies, fluid, fracture, voxel, queries, events | [mps-core](agent-map/core/mps-core.md) |
| a planet's gravity, an orbit, a frame, a domain, a save file, radio, flight | [mps-cosmos](agent-map/cosmos/mps-cosmos.md) |
| a Java method, `MPSNative`, a JNI symbol | [mps-jni](agent-map/host/mps-jni.md) |
| an arena offset, a body slot, `sun.misc.Unsafe` | [mps-unsafe](agent-map/arena/mps-unsafe.md), [mps-arena](agent-map/arena/mps-arena.md) |
| a symbol in a generated C header | [mps-core](agent-map/core/mps-core.md) or [mps-cosmos](agent-map/cosmos/mps-cosmos.md) — grep the header |
| where my new module's test goes | [mps-test](agent-map/test/mps-test.md) |
| why the gate is red, which file is generated | [gate](agent-map/contracts/gate.md) |
| GPU parity, a backend, a kernel | [gpu](agent-map/gpu/mps-gpu.md) |
| a cross-crate rule, a dependency direction | [cross-crate](agent-map/contracts/cross-crate.md) |
| a rule that looks wrong but is deliberate | [traps](agent-map/contracts/traps.md) |

---

## 3. Reading rules

- Every crate page has the same five blocks: **Owns**, **Where things are**, **Don't break**,
  **Prove it**, **Change it**. Jump to the block you need; no page is longer than a screen or two.
- A module's `//!` header is the highest-value text in the repository — read 20–40 lines of it rather
  than 2,000 lines of body.
- **Never read** `target/`, `.cargo-home/`, `Cargo.lock`, or `rapier/` beyond one pinpointed API
  (1,492 `.rs`, its own workspace).
- **Never re-derive a count**: [metrics.rs](../crates/mps-web/src/metrics.rs) is 57 lines and is the
  generated source of truth.
- Binding rules are [AGENTS.md](../AGENTS.md); plans and open work are [POA.md](POA.md).

---

## 4. Adding to this map

One directory per category, one file per crate, named after the crate — for example
[agent-map/gpu/mps-vulkan.md](agent-map/gpu/mps-vulkan.md) or
[agent-map/core/mps-core.md](agent-map/core/mps-core.md). A new page **must be linked from this
index**: the docs guard requires every page
under `devlog/` to be reachable from [main.md](main.md), and this index is how it stays reachable.
Update the one page your change affects — not the others.
