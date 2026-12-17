#!/usr/bin/env bash
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/env.sh"
GUI=true
[ "$1" = "--headless" ] && GUI=false

"$SCRIPT_DIR/stop_all.sh" > /dev/null 2>&1
for _ in $(seq 1 30); do
  if ! pgrep -f "arducopter|mavproxy.py|gz sim" > /dev/null && ! ss -ltn 2>/dev/null | grep -q ":5760 "; then
    break
  fi
  sleep 1
done
mkdir -p "$REPO_DIR/.run"
LOG="$REPO_DIR/.run/sim.log"
cd "$REPO_DIR/.run"
nohup ros2 launch uav_nav sim.launch.py gui:=$GUI > "$LOG" 2>&1 &
echo $! > "$REPO_DIR/.run/sim.pid"
echo "Simulation starting (log: .run/sim.log), waiting for EKF/GPS (up to 3 min)..."
for _ in $(seq 1 180); do
  if grep -q "is using GPS" "$LOG" 2>/dev/null; then
    sleep 5
    echo "Simulation ready"
    exit 0
  fi
  sleep 1
done
echo "Timeout: the simulation did not become ready, see $LOG"
exit 1
