# Local Console Implementation Plan

**Goal:** Local GUI dispatch, telemetry, image/error return for split smalldog workflow.
**Spec:** docs/superpowers/specs/2026-11-03-local-console-design.md

- [x] Add tests for single-job dispatch, whitelisted/quoted commands, execution preflight, matching-job PLACE/CANCEL, errors and API request protection.
- [x] Implement edge status/events and shared hardware flock without changing motion, keep ordinary CLI compatible.
- [x] Implement local console job manager/HTTP API and task-bound artifact return.
- [x] Build responsive HTML/CSS/JS workbench and verify with browser screenshots/interaction.
- [x] Deploy small edge changes, launch GUI and run real status/camera/previews only; run regression suites and independent review.

Validation: demo/workflow suite 61 passed with `PYTHONPATH=/home/dell/Github/pyAgxArm:/home/dell/.local/lib/python3.10/site-packages demos/dog_piper/.venv/bin/python -m unittest discover -s demos/dog_piper`; original grab 23 passed using fastsam; table estimator 10 passed using demo venv. Console subset 11 passed in fastsam after final test additions. Python compilation, Bash and JavaScript syntax, and `git diff --check` passed. Initial full-suite attempts with only fastsam or an unextended demo venv failed on missing planning/SDK dependencies; the existing split dependency setup above resolves them without new packages.

Browser QA: desktop 1440x1060 and mobile 390x844; real status/link check/grab preview/place preview/camera success/camera no-target error. No browser errors after favicon handling. Screenshots: `runs/console-preview.png`, `runs/console-mobile-preview.png`, `runs/console-error-preview.png`. Latest red-cube result: score 0.93956, 3504 mask pixels, recognition transport+encode+inference 0.40524s (not button-to-image time). CAN1 absent, execution disabled; no robot motion. Local child-process test covers an un-terminated prompt, PLACE input, success, simulated SSH 255, and preflight rejection.

Independent review found a place-image label ambiguity: table observation masks represent valid depth rather than the selected support region. Fixed action-specific labels and explanatory text; no planner behavior changed.
