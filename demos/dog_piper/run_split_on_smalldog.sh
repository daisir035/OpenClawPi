#!/usr/bin/env bash
set -euo pipefail
ROOT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
export DOG_PIPER_SAM3_URL="${DOG_PIPER_SAM3_URL:-http://127.0.0.1:8603}"
export DOG_PIPER_PLAN_URL="${DOG_PIPER_PLAN_URL:-http://127.0.0.1:8604}"
export DOG_PIPER_PLANNER_PYTHON="${DOG_PIPER_PLANNER_PYTHON:-$ROOT_DIR/.venv/bin/python}"
export DOG_PIPER_CAN="${DOG_PIPER_CAN:-can1}"
NEEDS_LOCK=false
case "${1:-}" in camera|status|check|gc|enable|home|can-reset) NEEDS_LOCK=true ;; esac
for argument in "$@"; do
  if [[ "$argument" == --execute ]]; then NEEDS_LOCK=true; fi
done
if [[ "$NEEDS_LOCK" == true && "${DOG_PIPER_TASK_LOCKED:-}" != 1 ]]; then
  mkdir -p "$ROOT_DIR/demos/dog_piper/runs"
  exec flock -n -E 75 "$ROOT_DIR/demos/dog_piper/runs/.hardware-task.lock" \
    env DOG_PIPER_TASK_LOCKED=1 "$0" "$@"
fi
if [[ "${1:-}" == gc ]]; then
  exec "$ROOT_DIR/.venv/bin/python" "$ROOT_DIR/demos/dog_piper/arm_only_retention.py" gc \
    --root "$ROOT_DIR/demos/dog_piper/runs/gui" "${@:2}"
fi
if [[ -n "${DOG_PIPER_GUI_JOB_ID:-}" && "${DOG_PIPER_RETENTION_WRAPPED:-}" != 1 ]]; then
  exec "$ROOT_DIR/.venv/bin/python" "$ROOT_DIR/demos/dog_piper/arm_only_retention.py" run \
    --root "$ROOT_DIR/demos/dog_piper/runs/gui" --job-id "$DOG_PIPER_GUI_JOB_ID" -- "$0" "$@"
fi
case "${1:-}" in
  status)
    exec "$ROOT_DIR/.venv/bin/python" "$ROOT_DIR/demos/dog_piper/arm_only_edge_status.py"
    ;;
  enable|home|can-reset)
    exec "$ROOT_DIR/.venv/bin/python" "$ROOT_DIR/demos/dog_piper/arm_only_maintain.py" "$1"
    ;;
  check)
    "$ROOT_DIR/.venv/bin/python" "$ROOT_DIR/demos/dog_piper/arm_only_plan_client.py" check
    exec "$ROOT_DIR/.venv/bin/python" "$ROOT_DIR/demos/dog_piper/arm_only_sam3_remote.py" "$@" --url "$DOG_PIPER_SAM3_URL"
    ;;
  camera)
    exec "$ROOT_DIR/.venv/bin/python" "$ROOT_DIR/demos/dog_piper/arm_only_sam3_remote.py" "$@" --url "$DOG_PIPER_SAM3_URL"
    ;;
esac
exec "$ROOT_DIR/demos/dog_piper/run_on_smalldog.sh" "$@"
