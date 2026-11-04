# Workflow-first console and plan playback

The user clarified that the console primarily dispatches separate grasp and place workflows and must visualize planned robot actions. Keep the existing execution controls, fresh preflight and PLACE gate. No motion is needed to implement or verify this UI change.

Use the already installed Viser/yourdfpy renderer in a loopback iframe. A local atomic JSON snapshot supplies display-only trajectory keyframes to that viewer. This avoids another mesh loader, frontend framework or robot command channel. Alternatives: a new Three.js viewer duplicates URDF handling; the existing whole-chain simulation replay shows a different trajectory and would misrepresent this task's plan.

The left rail leads with grasp/place execution and their separate preview buttons. The central large panel shows the URDF arm/dog, TCP path, stage playback, seek and speed. Camera diagnostics and images remain secondary, with logs on the right. Keep the existing slate/blue palette and system Chinese typography.

Workflow preview uses configured home/raised/observation/return poses, with an explicit missing-target-plan stage. Historical replay reads existing saved grasp/place plans and labels them historical. During a new real workflow, clear the old displayed plan; new planner events update only that task's view. Reference observation transitions, planned joint interpolation, and historical/current provenance remain visible. This is not measured motion or a dynamics/safety proof. The dog posture is fixed reference geometry, never a dog command.

The viewer has no CAN/SDK imports or execution API. Existing command preflight, collision checks, age checks and PLACE/CANCEL semantics remain unchanged. Place confirmation does not depend on the rendering service being healthy.
