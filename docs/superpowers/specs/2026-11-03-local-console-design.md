# Local split-arm web console

Intent: a local browser GUI dispatches existing smalldog actions and reports status, recognition frames, execution logs and errors. Keep existing local-GPU/SSH/edge control architecture.

Use a loopback Python HTTP backend, plain HTML/CSS/JS and whitelisted SSH commands. One active job, unique run directory, bounded logs and persistent job reports. Edge wrapper owns a hardware-task flock across camera/status/execute jobs; previews do not touch hardware. No arbitrary shell or filesystem API. Bind localhost, validate Host/Origin and use an in-memory CSRF token on JSON mutations.

Actions: read-only hardware status, SAM3 link check, camera recognition, grasp/place previews, explicit grasp/place execution. Execution requires operator acknowledgement and fresh edge feedback, CAN UP and enabled joints; no arm motions are used to test the GUI. Placement emits a structured confirmation event with current plan and awaits PLACE/CANCEL from the matching browser job. Cancellation at this gate retains the existing holding behavior. No fake software emergency-stop control.

UI: cool white/slate workbench, blue action controls, amber pending confirmation and red failures. Persistent header shows connection freshness; left command rail, large central sensor view (RGB/mask/depth), right scrollable console, bottom recent tasks. System sans type for Chinese, normal monospaced log text. Avoid decorative hero/marketing cards; actual sensor data is the primary visual.

Artifacts are copied from the job's fixed remote run directory, never arbitrary user paths. Camera errors preserve raw images; recognition failures retain logs and visible reasons. A service error never triggers a retry of robot movement. Logs/images are task-bound, with timestamps and snapshot labels rather than claiming live video.

Alternatives: adapting the existing placement snapshot window alone cannot dispatch tasks or manage interactive confirmations; a new frontend framework adds dependencies without helping this bounded local tool. Extend existing workflows with small structured events and a standalone local console.
