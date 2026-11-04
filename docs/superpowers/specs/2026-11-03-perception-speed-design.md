# Grab/place perception speed

Approved direction: retain SAM3 names, confidence threshold and pixel-mask contract; optimize existing flow.

Use a local, user-private Unix socket worker to keep SAM3 loaded between the existing short-lived capture commands. Start/check it before RGB-D acquisition. Each request reads the new raw observation and returns only that observation's mask and score; do not cache images/results. Serialize inference, bound startup/request waits, release the worker after 600 seconds idle, and provide status/stop commands. Keep the existing direct segmentation function reusable by the worker.

Placement remains depth-only. Add durable per-stage timings to capture and both planners, including failed stages. Keep timestamps, frame matching, pose/grip checks, collision sampling and PLACE confirmation. Do not change motion, calibration, confidence or model precision. Reuse saved observations for tests/benchmarks; no hardware execution.

Alternatives: a per-process cache cannot survive current subprocess boundaries; replacing the segmentation model adds accuracy validation and is deferred. The worker is the selected implementation choice for cross-command reuse.
