# Dispatcher checkpoint

## 2026-12-14 16:38:44

- Same-frame separation now rejects overflow and preserves finite components. All 47 frame tests, workspace tests and `cargo check` passed.
- Review the mirror read timing test under scheduler stalls and preserve the continuous publication checks.

## 2026-12-14 16:29:36

- Direct rotated position queries now reject overflow. All 47 frame tests, 27 frame scope tests, workspace tests and `cargo check` passed.
- Check same-frame separation with finite endpoints whose difference overflows. Mirror read timing remains a separate follow-up.

## 2026-12-14 15:22:09

- Reparenting rejects non-finite positions and velocities before updating local state. Both regression cases failed before the fix. All 27 frame scope tests, workspace tests and `cargo check` passed.
- Review non-finite results from direct frame position queries, especially rotated paths. Mirror read timing remains a separate follow-up.

## 2026-12-14 14:46:04

- The resize stress test now stops retrying a full ring on shutdown. All ten ingress tests, workspace tests and `cargo check` passed. Production queue behavior is unchanged.
- Check whether reparenting into a rotated frame can store non-finite local state when finite coordinates overflow during conversion. Keep mirror read timing on the follow-up list.

## 2026-12-14 13:33:57

- Queued forces and torques now honor the caller's wake-up flag. All ten ingress tests and the workspace tests and check passed.
- Review the resize test's shutdown loop. A writer can retry a full ring while the consumer waits for it to exit. Concurrent re-enable still requires quiescent producers.
- Follow up on mirror-read timing under contention and non-finite positions on translated and rotated frame paths.

## 2026-12-14 13:15:24

- Frame conversion preserved a 1000 m offset at a shared origin of 1e21 m in both directions. Separation queries still reported precision exhaustion.
- All 47 frame tests, the full workspace tests and `cargo check` passed. Review queued force and torque wake-up behavior next.

## 2026-12-14 10:27:08

- RapierForce eclipse attenuation now uses body-center-relative geometry shared by solar radiation and solar wind; the translated shadow regression passed. Solar tests passed 18/18, the full workspace retry passed 2,714 tests with 22 ignored, and `cargo check` passed. One unrelated mirror-read latency timeout in the first full run passed in isolation and on the full retry.
- Independent review found the explicit-integrator eclipse path still uses origin-relative geometry; keep it as a separate follow-up. Another reviewed candidate is preserving small local frame offsets across very large common origins; no changes for either candidate are included in this round.

## 2026-12-14 09:56:24

- JNI celestial root position now reports output-copy failure only after successful lookup and preserves nonzero lookup results. Full tests and cargo check passed.
- Review cross-root gravity only after clarifying its established test contract; the current mirror expects another root to affect the trajectory.

## 2026-12-14 09:38:52

- Magnetic torque now expires after each step. Both user torque policies passed the regression test and the workspace checks passed.
- Review JNI celestial position output failures next. Cross-root gravity has an existing test that explicitly expects the current behavior.

## 2026-12-14 09:25:02

- Both kinematic setter orders passed after the translation fix. The baseline mirror read timeout passed on isolated and full reruns.
- Keep the existing explicit integration edits separate. Investigate persistent magnetic torque, cross-root gravity and JNI copy results next.

## 2026-12-14 01:54:25

- The zonal gradient passed J2 and J3 checks. The previous pending workspace changes were recorded separately in 55e6936.
- Review the explicit integrator when central positions are missing, fixed-step accumulation across thirteen equal calls and the JNI polling restoration result.

## 2026-12-14 01:33:33

- The parallel drag callback now skips unavailable central positions without losing other forces. See the matching development log.
- Repeat the core and cosmos audits after interrupted review sessions. Check the separate integrator path for an early return on missing central positions.
- Recheck the reported zonal gravity gradient, listener polling restoration and module mirror path matching before selecting further changes.
- The working tree contains other pending edits. Generated metrics reflect 16 additional tests outside the callback patch. Keep them with the corresponding tests.
