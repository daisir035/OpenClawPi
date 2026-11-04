#!/usr/bin/env bash
set -euo pipefail
ROOT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
export DOG_PIPER_CAN="${DOG_PIPER_CAN:-can1}"
export DOG_PIPER_PLANNER_PYTHON="${DOG_PIPER_PLANNER_PYTHON:-$ROOT_DIR/.venv/bin/python}"
for argument in "$@"; do
  if [[ "$argument" == "--execute" ]]; then
    "$ROOT_DIR/.venv/bin/python" -c 'import pybullet, pyrealsense2, pyAgxArm, yourdfpy'
    break
  fi
done
exec "$ROOT_DIR/.venv/bin/python" "$ROOT_DIR/demos/dog_piper/arm_only_workflow.py" "$@"
