# Console plan visualization implementation

- [x] Pure trajectory builder with tests for workflow-only previews, full grasp/place stages, gripper state and invalid/mismatched plans.
- [x] Reuse Viser/URDF for a display-only localhost viewer, animated keyframes, TCP path, support/object envelopes and explicit provenance.
- [x] Bridge planner events into the active GUI job and atomically update the viewer snapshot; add fixed historical replay actions.
- [x] Make grasp/place workflows primary and the 3D view central; retain camera/errors/logs/confirmation.
- [x] Verify offline suites, deploy event changes, restart the idle console and inspect browser views. Do not command robot motion.

Evidence: 70 demo/workflow tests + 23 original grasp + 10 table estimation tests passed (103 total). The console/trajectory subset contains 20 tests. Viewer browser QA covered full historical grasp playback, grasp/place stage jumps, local grab/place reference previews and the full-width canvas. The responsive layout retains existing breakpoints; no new narrow-screen screenshot was taken for this revision. Screenshots live in `demos/dog_piper/runs/console-{grab,place}-plan-preview.png`.

Independent review checked coordinates/TCP/phase ordering and display/control separation. Fixed occupied viewer ports (preflight bind plus exact Viser port check), and kept virtual-envelope labeling for both current and historical empty-run plans. No CAN actions were sent; `can1` remains absent and actual dispatch buttons remain disabled. Plan-event integration is covered offline, not a hardware workflow claim.
