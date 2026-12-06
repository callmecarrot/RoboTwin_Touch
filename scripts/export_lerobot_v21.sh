#!/usr/bin/env bash
# Convert collected teleop episodes to a LeRobot v2.1 dataset (H.264 videos) with RoboTwin's
# XPolicyLab converter. Needs lerobot==0.3.3: $LEROBOT_PYTHON, else the conda env "lerobot21".
#
#   bash scripts/export_lerobot_v21.sh <task|"*"> [repo_id] [extra converter args...]
#
# Output: $HF_LEROBOT_HOME/<repo_id>  (default HF_LEROBOT_HOME = <project>/lerobot_datasets)
set -euo pipefail
PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$PROJECT/scripts/env.sh"
TASK="${1:?usage: export_lerobot_v21.sh <task|\"*\"> [repo_id] [extra args]}"
shift
REPO_ID="${1:-touch_teleop_$( [[ "$TASK" == "*" ]] && echo all || echo "$TASK")}"
shift || true

CFG="$PROJECT/configs/teleop.yml"
ROBOTWIN_ROOT="${ROBOTWIN_ROOT:-$(awk '/^robotwin_root:/{print $2}' "$CFG")}"
ROBOTWIN_ROOT="$(cd "$PROJECT" && cd "${ROBOTWIN_ROOT/#\~/$HOME}" && pwd)"   # relative = to this project
DATA_NAME="$(awk '/^data_name:/{print $2}' "$CFG")"
LEROBOT_PY="${LEROBOT_PYTHON:-$(conda_python lerobot21)}"
export HF_LEROBOT_HOME="${HF_LEROBOT_HOME:-$PROJECT/lerobot_datasets}"
export PATH="$(dirname "$LEROBOT_PY"):$PATH"

PENDING=$(comm -23 \
  <(ls "$ROBOTWIN_ROOT/data/$DATA_NAME/"$TASK"/aloha_agilex/teleop_raw/" 2>/dev/null | sed 's/\.pkl$//' | sort) \
  <(ls "$ROBOTWIN_ROOT/data/$DATA_NAME/"$TASK"/aloha_agilex/data/" 2>/dev/null | sed 's/\.hdf5$//' | sort) | wc -l)
if [[ "$PENDING" -gt 0 ]]; then
  echo "WARNING: $PENDING saved episode(s) are not rendered yet; run scripts/render_pending.py first to include them."
fi

cd "$ROBOTWIN_ROOT"
echo "Converting $DATA_NAME.$TASK.aloha_agilex -> $HF_LEROBOT_HOME/$REPO_ID (LeRobot v2.1)"
"$LEROBOT_PY" "$PROJECT/scripts/lerobot_convert.py" "$DATA_NAME.$TASK.aloha_agilex" --repo_id "$REPO_ID" "$@"
