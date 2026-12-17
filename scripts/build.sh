#!/usr/bin/env bash
set -e
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
cd "$REPO_DIR"
colcon build --symlink-install --packages-select uav_nav
echo "Build finished. Run: source scripts/env.sh"
