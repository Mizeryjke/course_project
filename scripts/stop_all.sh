#!/usr/bin/env bash
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
for pidfile in "$REPO_DIR/.run/mission.pid" "$REPO_DIR/.run/sim.pid"; do
  if [ -f "$pidfile" ]; then
    kill -INT "$(cat "$pidfile")" 2>/dev/null
    rm -f "$pidfile"
  fi
done
sleep 3
for p in "uav_nav/" "async_slam_toolbox_node" "ros2 launch uav_nav" "ros2 launch ardupilot_gz_bringup" \
         "gz sim" "arducopter" "micro_ros_agent" "parameter_bridge" "robot_state_publisher" \
         "topic_tools/relay" "rviz2" "mavproxy.py"; do
  pkill -f "$p" 2>/dev/null
done
sleep 1
pkill -9 -f "gz sim" 2>/dev/null
echo "Stopped"
