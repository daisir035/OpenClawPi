# Perception Speed Implementation Plan

> **For agentic workers:** Use inline execution in the current checkout, preserving existing uncommitted work.

**Goal:** Remove repeated SAM3 startup from consecutive grasps and expose grab/place stage costs.
**Architecture:** User-private local worker reuses the existing SAM3 segmentation code. Capture preloads before acquiring RGB-D; planners and capture write stage timing sidecars.
**Tech Stack:** Python standard library, existing NumPy/Pillow/PyTorch/SAM3.
**Spec:** docs/superpowers/specs/2026-11-03-perception-speed-design.md

## Global Constraints

No hardware execution or new dependency. Keep current model precision, threshold, RGB-D/pose/freshness and motion checks. Preserve unrelated changes; no commits or worktree migration of the existing untracked demo.

## Review Focus

Worker startup races; invalid/stale worker identity; inference errors must not reuse old masks; idle/stop resource release; depth placement must never import Torch.

### Task 1: Reusable SAM3 worker
- [x] Write and run failing tests for two independent clients using fresh observations, invalid/no-target recovery and worker stop.
- [x] Add arm_only_sam3.py: ensure_ready(), segment(capture, name), status/stop CLI; bounded JSON over user-private Unix socket, startup lock, 600s idle timeout.
- [x] Cache processor only inside the existing segmentation function's process; prewarm worker before read_arm/camera startup.
- [x] Run offline worker and existing named-grasp tests; benchmark saved RGB with a real GPU worker.

### Task 2: Stage timings and integration
- [x] Test timing persistence on success/failure.
- [x] Add arm_only_timing.py and capture/grasp/place stage timings, keeping artifact names separate.
- [x] Remove duplicate RGB PNG save; document lifecycle, timing artifacts and measured scope.
- [x] Run demo, grab and place test suites, syntax and diff checks; review changed code and compare saved-image masks.

## Verification results

- Demo/flow suite: 37 tests passed using the existing SDK and user-site CAN dependencies via `PYTHONPATH=/home/dell/Github/pyAgxArm:/home/dell/.local/lib/python3.10/site-packages`.
- Existing grab suite: 23 passed; place estimator suite: 10 passed. Total: 70.
- `demo.py --check`: PASS, 221 samples, hardware_connected=false.
- Changed Python files compile; `git diff --check` clean.
- Real GPU worker: cold startup 6.514s; independent clients ready in 0.00046/0.00040s and inferred different saved RGB images in 0.293/0.172s. Same worker, both masks exactly match their corresponding saved masks. Evidence: demos/dog_piper/runs/perception_speed_20261103/benchmark.json.
- Independent read-only review found a mismatched-client stop could stop another worker. Added reproducing test, then validated identity server-side before dispatch; regression now passes. Also preserved planner JSON stdout by moving timing logs to stderr, with a regression test.
- No camera/CAN/hardware execution. GPU worker stopped after benchmarking. Existing uncommitted work preserved; no commits or remote deployment.
