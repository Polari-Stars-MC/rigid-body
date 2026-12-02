# Development Index Directory.

# Locked：

# Plans

- [POA.md](POA.md) — ideas and the live plan queue

# Logs

- [2026-12-01_21-21-33.md](logs/2026-12-01_21-21-33.md) — restore the acceptance gate after the
  structural overhaul
- [2026-12-01_23-08-18.md](logs/2026-12-01_23-08-18.md) — reject the point-less command 12 and
  prove the headers link
- [2026-12-02_09-51-56.md](logs/2026-12-02_09-51-56.md) — repair gravity paths and shared-memory safety
- [2026-12-02_10-30-00.md](logs/2026-12-02_10-30-00.md) — repair audited formula, Cosmos, Core FFI, JNI, tooling, and documentation issues
- [2026-12-02_11-20-00.md](logs/2026-12-02_11-20-00.md) — continue audited-contract repairs
- [2026-12-02_12-00-00.md](logs/2026-12-02_12-00-00.md) — complete remaining contract follow-ups
- [2026-12-02_21-21-53.md](logs/2026-12-02_21-21-53.md) — restore the `mps-cosmos` build and re-open the acceptance gate
- [2026-12-02_22-06-20.md](logs/2026-12-02_22-06-20.md) — stop the JNI surface from faulting the JVM and fix the builder use-after-free

log: 2026-12-01 21:21:33 — restore the acceptance gate: Rust web audit, capability map removed, docs guards retargeted.
log: 2026-12-01 23:08:18 — command 12 now reports ERR_UNSUPPORTED instead of applying at the centre of mass, and a link-time guard proves every header-declared symbol exists in the default build.
log: 2026-12-02 09:51:56 — fix spherical gravity, 3D Barnes–Hut, rotating-frame integration, backend reporting, and shared-memory validation.
log: 2026-12-02 10:30:00 — repair audited formula, Cosmos, Core FFI, JNI, tooling, and documentation boundary issues.
log: 2026-12-02 11:20:00 — continue audited-contract repairs: formula consolidation, JNI fixture guards, archive compatibility, and P3 surface tests.
log: 2026-12-02 12:00:00 — complete remaining contract follow-ups: Cosmos references, P3 tests, archive compatibility, and JNI coverage.
log: 2026-12-02 21:21:53 — make `mps-cosmos` compile again by giving `AccelContext::celestial_positions` its per-source `Option` type, add the cross-root degradation test, clear the five clippy blockers, and regenerate the headers and metrics.
log: 2026-12-02 22:06:20 — route every by-value JNI pointer argument through a null guard so a bad `long` returns `ERR_NULL_POINTER` instead of faulting the JVM, and transform the builder in place in `cosmosBuilderLockTranslations` so the Java-side handle stops dangling.
