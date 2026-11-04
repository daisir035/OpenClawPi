# Placement Return Check Reuse Implementation Plan

**Goal:** Reduce duplicate static collision queries on exact reversed placement paths.
**Spec:** docs/superpowers/specs/2026-11-03-place-return-checks-design.md
**Scope:** Existing shared collision_check, offline regression tests and usage documentation; no hardware or deployment.

- [x] Add real PyBullet synthetic-arm tests: clear forward/reverse parity, new open-finger collision, newly placed-object collision. Run RED before editing production code.
- [x] Cache approach static arm/table and clutter checks only within one call. Reuse only matching reversed endpoints/count; keep full fallback. Return reports retain six phases and annotate reused samples.
- [x] Run tests, compare old/new complete planning and collision-only time on the same saved capture, and write evidence.
- [x] Run all demo/grab/place checks, review changes, and document physical execution limits.

## Implementation and evidence

- Real PyBullet tests cover reference/reuse clearance parity, open-finger return obstacle, newly placed object return collision, failed-candidate cleanup, model load reuse and another physics-client isolation.
- Profiling showed loadURDF dominates (~0.5s/candidate); added per-planning-call collision_model reuse with ExitStack. Single-candidate return reuse alone produced little whole-planning gain, so the final benchmark includes model reuse as well.
- Three alternating runs per mode on one saved scene: collision including load median 5.124 -> 0.844s (-83.5%); total planning 6.596 -> 2.327s (-64.7%). All six runs tried 9 candidates and selected identical joints and place point. Final report: demos/dog_piper/runs/place_return_checks_20261103/benchmark.json.
- Independent review of return reuse and shared model lifetime found no substantive issues. No hardware execution or remote deployment.
- During full regression one named-grasp subprocess exited -11 with no stderr; isolated full named-grasp suite passed with faulthandler enabled. Final full-suite rerun passed 42/42 with faulthandler enabled; cause remains unconfirmed and the observation is retained.

Final verification: demo/flow 42/42, existing grab 23/23, place estimator 10/10 (75 total); model check PASS with 221 samples, changed Python files compile and git diff --check clean.
