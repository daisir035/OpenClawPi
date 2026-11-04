# Dog PiPER Demo Implementation Plan

> **For agentic workers:** Implement inline in this session, following the approved design.

**Goal:** Display the combined URDF with lying grab observation at J1 -90° and standing place observation at +90°.
**Architecture:** Independent Python Viser viewer, standard URDF loader, YAML pose source. No hardware imports or calls.
**Tech Stack:** Python, Viser, yourdfpy, NumPy, PyYAML.
**Spec:** `docs/superpowers/specs/2026-11-02-dog-piper-demo-design.md`

## Constraints and review focus
- Preserve existing uncommitted work and source assets.
- Resolve mesh paths relative to the supplied URDF; reject missing resources.
- Map dog poses by joint name and reject out-of-limit values.
- Timeline ends at standing/+90° without wrapping; seek and replay remain usable.
- Ground adjustment is geometric; no collision or dynamics claims.
- Reject missing joints and nonfinite configuration; display J2–J6 demo values.

## Tasks
- [x] Add model loading, validated named poses and a pure timeline sampler in `demos/dog_piper/demo.py`.
- [x] Add interactive viewer with ground, side labels, phase status, seek, pause and replay.
- [x] Validate endpoints, transitions, mesh availability and joint limits with `--check`; inspect browser rendering and controls.
- [x] Document installation, launch and demo limitations in `demos/dog_piper/README.md`.

## Execution notes
User approved implementation. Reuse current checkout; scope all edits to new demo and design/plan files. No additional approval gate or commits required.

Validation: `--check` passed 181 samples and 227 visual geometries; 3 timeline tests passed. Browser confirmed endpoint seeking, playback, pause, and automatic stop at 18 s. No browser console errors; automated browser used software WebGL. Existing source assets and hardware workflows unchanged.
