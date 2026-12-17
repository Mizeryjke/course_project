#!/usr/bin/env bash
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/env.sh"
SCENARIO="${1:-T2}"; shift || true
ARGS=(); NAME=""; MARGIN=""; SIGN=""
while [ $# -gt 0 ]; do
  case "$1" in
    --margin)   MARGIN="$2"; ARGS+=("safe_margin:=$2"); shift 2 ;;
    --speed)    ARGS+=("max_speed:=$2"); shift 2 ;;
    --sign)     SIGN="$2"; ARGS+=("offset_sign:=$2"); shift 2 ;;
    --obstacle) ARGS+=("obstacle_x:=$2" "obstacle_y:=$3"); shift 3 ;;
    --seed)     ARGS+=("obstacle_seed:=$2"); shift 2 ;;
    --name)     NAME="$2"; shift 2 ;;
    --rviz)     ARGS+=("rviz:=true"); shift ;;
    *) echo "Unknown option: $1"; exit 2 ;;
  esac
done
if ! ros2 topic list 2>/dev/null | grep -q "/ap/v1/status"; then
  echo "Simulation is not running. Start it first: scripts/start_sim.sh"; exit 1
fi
[ -z "$NAME" ] && NAME="$(date +%Y%m%d_%H%M%S)_${SCENARIO}${MARGIN:+_m$MARGIN}${SIGN:+_s$SIGN}"
RUN_DIR="$REPO_DIR/runs/$NAME"
mkdir -p "$RUN_DIR" "$REPO_DIR/.run"
echo "Scenario $SCENARIO, run directory runs/$NAME"
ros2 launch uav_nav mission.launch.py scenario:="$SCENARIO" run_dir:="$RUN_DIR" "${ARGS[@]}" \
  > "$RUN_DIR/launch.log" 2>&1 &
echo $! > "$REPO_DIR/.run/mission.pid"
tail -f "$RUN_DIR/launch.log" --pid=$! | grep --line-buffered -E "\] \[(mission_manager|planner|scenario_runner|system_check|safety_monitor)\]|ERROR"
wait $! 2>/dev/null
rm -f "$REPO_DIR/.run/mission.pid"
if [ -f "$RUN_DIR/summary.json" ]; then
  echo "=== summary (runs/$NAME/summary.json)"; cat "$RUN_DIR/summary.json"
elif [ -f "$RUN_DIR/system_check.json" ]; then
  echo "=== system check (runs/$NAME/system_check.json)"; cat "$RUN_DIR/system_check.json"
else
  echo "No summary was written, see runs/$NAME/launch.log"
fi
