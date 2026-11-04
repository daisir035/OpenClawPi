# smalldog hardware and local GPU SAM3

User request: implement an efficient viable framework with arm attached to smalldog and SAM3 on this computer.

Chosen layout: D435i + CAN + observation geometry + planning + execution stay on smalldog. This computer retains the existing persistent SAM3 worker. A small loopback HTTP adapter exchanges one lossless PNG RGB frame and one packed binary mask over an SSH reverse tunnel. Depth, intrinsics, arm pose and observation timestamps never leave the hardware-side capture. No video streaming, remote joint servo, ROS migration, new dependency or reduced precision.

Before capture, the edge calls ready to load/check the local model. Each segmentation request has a new ID and explicit target; response ID, name, shape, mask length, score and request duration are validated. No result cache, automatic retry or silent local-CPU fallback. Network/model failure stops observation before planning/execution. Robot-side timestamps retain current freshness checks without clock synchronization.

Ports bind only loopback; SSH is the authentication/encryption boundary. Existing standalone local workflow remains default without DOG_PIPER_SAM3_URL. Deployment wrapper on smalldog enables the remote backend explicitly. Keep PLACE, current holding/pose checks and existing motion untouched. Integration uses saved images and optional read-only camera capture, never enabling/moving/gripping.

Alternatives: LAN-exposed HTTP adds authentication/transport management; ROS2/gRPC adds dependencies and migration; transmitting continuous RGB-D consumes bandwidth without helping one-shot segmentation. One-shot RGB via the existing SSH connection is the selected implementation choice.

Live clarification: user says smalldog is powered on and only the camera is currently connected. Add an explicit camera-only diagnostic path that never imports/calls the arm SDK, saves no base transform/joint state and marks motion_ready=false. Physical arm validation is pending actual connection. Current configured smalldog.local does not resolve; a wired neighbor cannot be authenticated with the configured key, so do not alter credentials or enable devices.
