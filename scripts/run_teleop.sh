#!/usr/bin/env bash
# Start Touch X teleoperation data collection:   bash scripts/run_teleop.sh <task_name>
# Python: $ROBOTWIN_PYTHON, else the conda env "robotwin", else the python on PATH.
set -euo pipefail
PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$PROJECT/scripts/env.sh"
PY="${ROBOTWIN_PYTHON:-$(conda_python robotwin)}"
export PATH="$(dirname "$PY"):$PATH"   # RoboTwin calls `ffmpeg` from PATH
[[ -f "$PROJECT/haptics/libtouch_shim.so" ]] || bash "$PROJECT/haptics/build.sh"
cd "$PROJECT"
exec "$PY" -W ignore -m touch_teleop.teleop_app "$@"
