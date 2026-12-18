# AGENTS.md - AGI Work Guidelines

---

# Role of this file

- This file is the only agent entry point to this repo. Agents must read it fully before changing code.
- Only humans may modify this file.
- Inject this file as a prompt; do not compress it. If a prompt already exists, merge this file in fully and give it highest priority.
- Before exploring the tree, read `devlog/agent-map.md`: it indexes one page per crate, and only the
  page your task needs has to be opened. Chinese: `devlog/agent-map-zh.md`.
- `AGENTS-zh.md` is a Chinese translation of this file for human readers. It is not an entry point;
  this file wins on any disagreement, and it changes first.

---

- Main branch: main
- Version: 0.1.4
- Language / Runtime: rust-latest

---

## Project Overview
> (Motion Physics System) is a Rust physics engine that provides a stable C ABI for Java servers, enabling the JVM side to run double-precision rigid-body simulations, ranging from game physics to celestial motion at cosmic scales.
The project has the following structure:
1.Formula layer crate: mps-formula
2.General physics layer crate: mps-core
3.Space world crate: mps-cosmos
4.JNI export crate: mps-jni

There are 18 workspace members: the four layers above plus the shared-memory data plane
(`mps-arena`, `mps-mode-abi`, `mps-unsafe`), the second host cdylib (`mps-ffm`), the test mirror
(`mps-test`), the documentation site (`mps-web`), the loadable GPU stack (`mps-gpu-abi`,
`mps-gpu`, `mps-vulkan`, `mps-cann`, `mps-emu64`) and tooling (`xtask`, `mps-build-common`,
`mps-bindgen-macro`).

---

## Writing Rules
### 1.Hard Rules
> These rules are mandatory and must not be violated. Otherwise, the submission may be rejected outright.
- Source crates must not contain `#[cfg(test)]`; tests go into the `mps-test` mirror.
- New submodules must add a mirror file and a `pub mod` entry in the correct block.
- Every `extern "C"` must be wrapped with `ffi_guard`.
- Do not change published C ABI names/parameters; any change requires asking a human.
- Do not hand-edit generated artifacts (`include/*.h`, `metrics.rs`, the README scale tables, the generated Java classes).
- After changing the test count, run `dump-metrics` and `readme-metrics`, and commit the generated files.

### 2.Recommended
> These rules are for reference; submissions that seriously violate them may be rejected.
- For additions, the agent should ask the user for specific details about the content. If the user provides only a general overview, the agent should continue asking; if the questions prove ineffective, the agent should inform the user and terminate the session. If the user provides an implementation approach, the agent should try that approach first. If it cannot be implemented after attempting, or if the user has not provided a specific approach, the agent may supply one; after doing so, it must inform the user of the complete implementation plan and may begin implementation only after the user agrees.
- For removals, the agent should first inventory the content involved, clearly inform the user of the scope of changes and risks, and proceed only after the user agrees.
- For bug fixes, the user needs to provide details after reporting the bug. If the user does not provide specific details, the agent should continue asking; if the questions prove ineffective, the agent should inform the user and terminate the session. If the user has already identified the problem, the agent should prioritize fixing it according to the cause described by the user. If the issue cannot be resolved after attempting, the agent may investigate the problem on its own. Before modifying code, the agent must organize the complete trigger flow, inform the user, and resolve the issue only after the user confirms.

### 3.Miscellaneous
> This rule serves as a supplementary statement.
- All comments in this code must be in English. The language must be entirely English, and no fields in other languages may appear. If any exist, fix them to English.
- Commit messages should fully state the changes in English. Before committing, create a new text file under `devlog\logs` describing the changes. The file should be named by the modification date in the format `YYYY-MM-DD_HH-MM-SS.md`. At the same time, append a date-plus-change-summary after `log: ` in `devlog\main.md`; the summary should be one sentence.
- Class, method, and field names may use English only, and existing words should be reused where possible.
- Committed content must not contain system absolute paths.
- The commit title must be `YYYY-MM-DD_HH-MM-SS: brief commit summary`.
- Commit content must be human-readable.
- The committer should be extracted from `[user]` in `C:\Users\<current user>\.gitconfig`.
- Before the final commit review, explain to the human what is to be committed and let the human choose whether to commit. If `[user]` cannot be found in `C:\Users\<current user>\.gitconfig`, ask the user for their name and email.

---

## Developer Guide
> This guide serves as a reference and provides a detailed explanation of the project architecture and the potential risks of modifications.
- Dependencies are strictly one-way only; `mps-cosmos` must not depend on `mps-core`.
- Eight-level frame hierarchy; a 2^53 m star domain and a 2^80 m universe domain.
- Precision iron rule: in-frame coordinates are authoritative; `translation` is only a cache; force laws consume only `Offset`.
- `rapier/` is a separate project.
- `mps-formula` must not use `rapier` / handles / arena.
- Panics must unwind (`ffi_guard` depends on it).
- "Done" is one command: `cargo run -p xtask -- verify` — 12 steps, one exit code. `--list` prints them.
- Never run `cargo fmt --all`: it reflows the vendored `rapier/` fork against its own baseline. The
  gate formats the workspace members only.

---

## Planning or approach

### Planning or approach should go into `devlog/POA.md`. If it does not exist, create one. The specific template is as follows:

```markdown
#Ideas
- x001
- x002

# Plans
- [x] y001
- [ ] y002
```

---

## Special Notes

### Do not do anything outside the following directories or files. If you need to, approval is required.

- devlog/
- .github/
- crates/
- rapier/
- All existing files, except `AGENTS.md` and `AGENTS-zh.md` (both are human-only).

### Do not write any file formats other than those in the list below.

- *.rs
- *.md
- *.toml
- .gitignore
- .gitattributes
- *.java
- *.kotlin
- *.cpp
- *.c

