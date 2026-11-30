#!/usr/bin/env bash
set -euo pipefail
ROOT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
ACTION="${1:-}"
TARGET="${2:-smalldog}"
GPU_PYTHON="${DOG_PIPER_GPU_PYTHON:-/home/dell/miniforge3/envs/fastsam/bin/python}"
REMOTE_ROOT="/home/sunrise/OpenClawPi"
case "$ACTION" in
  gui)
    exec "$GPU_PYTHON" "$ROOT_DIR/demos/dog_piper/arm_console.py" --host "$TARGET"
    ;;
  serve)
    # Planning needs PyBullet (demo venv), SAM3 needs the GPU env; stop them together.
    "$ROOT_DIR/demos/dog_piper/.venv/bin/python" "$ROOT_DIR/demos/dog_piper/arm_only_plan_server.py" &
    PLANNER=$!
    trap 'kill "$PLANNER" 2>/dev/null || true' EXIT
    "$GPU_PYTHON" "$ROOT_DIR/demos/dog_piper/arm_only_sam3_remote.py" serve
    ;;
  tunnel)
    exec ssh -NT -o BatchMode=yes -o ConnectTimeout=6 -o ExitOnForwardFailure=yes \
      -o ServerAliveInterval=5 -o ServerAliveCountMax=3 \
      -R 127.0.0.1:8603:127.0.0.1:8603 -R 127.0.0.1:8604:127.0.0.1:8604 "$TARGET"
    ;;
  check)
    exec ssh -o BatchMode=yes -o ConnectTimeout=6 "$TARGET" \
      "$REMOTE_ROOT/demos/dog_piper/run_split_on_smalldog.sh check"
    ;;
  deploy)
    ssh -o BatchMode=yes -o ConnectTimeout=6 "$TARGET" "test -x $REMOTE_ROOT/.venv/bin/python"
    # Back up replaced code; preserve remote calibration, poses, assets and runs.
    rsync -av --backup --suffix=".before-split-$(date +%Y%m%d_%H%M%S)" --relative \
      -e 'ssh -o BatchMode=yes -o ConnectTimeout=6' \
      "$ROOT_DIR/./demos/dog_piper/arm_only_"{observe,camera,perception,timing,sam3_remote,grab,plan_core,plan_client,plan_grasp,plan_place,place,workflow,maintain}.py \
      "$ROOT_DIR/./demos/dog_piper/demo.py" \
      "$ROOT_DIR/./demos/dog_piper/arm_only_"{events,edge_status,retention}.py \
      "$ROOT_DIR/./demos/dog_piper/run_"{on_smalldog,split_on_smalldog}.sh \
      "$ROOT_DIR/./demos/dog_piper/"{SPLIT_SAM3,SMALLDOG_DEPLOYMENT,LOCAL_CONSOLE}.md \
      "$TARGET:$REMOTE_ROOT/"
    ;;
  *)
    printf 'Usage: %s {serve|tunnel|check|deploy|gui} [SSH-host]\n' "$0" >&2
    exit 2
    ;;
esac
