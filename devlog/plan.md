# PLAN

Live work queue. **Every line carries a completion timestamp** — that is the whole point of this file: an item without a date is an item nobody can tell is stale.

## Format

```text
- [x] done thing      -> 26:08:28 14:32:10
- [ ] open thing      -> 26:08:28 14:32:10
```

- `[x]` = done, `[ ]` = open. The arrow is the timestamp: **for `[x]` it is when it finished; for `[ ]` it is when it was last touched** (added, re-scoped, or re-confirmed as still open).
- `YY:MM:DD HH:MM:SS`, local time.
- An open item that has not been touched for a long time is a smell: either do it, re-scope it, or move it to "not doing" in [docs/ROADMAP.md](../docs/ROADMAP.md). Do not let it sit with an old date and pretend it is queued.

## Archiving

When this file exceeds ~20 completed items, or a phase ends, **append the completed block to [docs/plan-completed.md](../docs/plan-completed.md)** and delete it here. Archive order is chronological; never rewrite an archived line.

---

## Open

- [ ] Land `devlog/` restructure: CHANGE_LOG + summary + plan, retire `docs/adr/` and `docs/evidence/` -> 26:08:28 00:00:00
- [ ] Rewrite the 171 source comments that pointed at `docs/adr/*.md` so they still name a real place -> 26:08:28 00:00:00
- [ ] Regenerate `docs/CAPABILITY_MAP.md` + `metrics.rs`, run full suite, commit -> 26:08:28 00:00:00

## Done (this phase)

- [x] Measure the real cost of `docs/`: 762 KB / 178 files, 18k tokens of mandatory reading -> 26:08:27 00:00:00
- [x] Turn `AGENTS.md` into a sectioned index (opening cost 3,387 -> 693 tokens) -> 26:08:27 00:00:00
- [x] Split ADR-0059 (32 KB) into 0059 / 0061 / 0062 / 0063 -> 26:08:27 00:00:00
- [x] Add line-range tables of contents to `ARCHITECTURE.md` and `BOUNDARY.md` -> 26:08:27 00:00:00
- [x] Translate `AGENTS.md` to English, and record that the win was structural, not linguistic -> 26:08:28 00:00:00
- [x] Generate `devlog/CHANGE_LOG.md` with all 63 retired decisions, grouped by area -> 26:08:28 00:00:00
- [x] Generate `devlog/summary.md` with the 17 retired evidence claims + re-run commands -> 26:08:28 00:00:00
- [x] Delete `docs/adr/` and `docs/evidence/`; remove the two guards that only served them -> 26:08:28 00:00:00
