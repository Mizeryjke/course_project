#!/usr/bin/env bash
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ARDU_WS="${ARDU_WS:-$HOME/ardu_ws}"
export REPO_DIR ARDU_WS
export GZ_VERSION=garden
source /opt/ros/humble/setup.bash
source "$ARDU_WS/install/setup.bash"
export SDF_PATH="$SDF_PATH:$ARDU_WS/install/ardupilot_gazebo/share:$ARDU_WS/install/ardupilot_gz_description/share"
export GZ_SIM_RESOURCE_PATH="$GZ_SIM_RESOURCE_PATH:$ARDU_WS/install/ardupilot_gazebo/share:$ARDU_WS/install/ardupilot_gz_description/share"
if [ -f "$REPO_DIR/install/setup.bash" ]; then
  source "$REPO_DIR/install/setup.bash"
fi
