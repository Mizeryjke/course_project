#!/usr/bin/env bash
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
WORLD="${WORLD:-maze}"
if [ "$1" = "--remove" ]; then
  gz service -s "/world/$WORLD/remove" --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean \
    --timeout 3000 --req "name: \"$2\" type: MODEL"
  exit $?
fi
NAME="$1"; X="$2"; Y="$3"; SX="${4:-0.6}"; SY="${5:-0.6}"; H="${6:-3.0}"
[ -z "$Y" ] && { echo "Usage: $0 NAME X Y [SIZE_X SIZE_Y HEIGHT]"; exit 2; }
SDF=$(python3 -c "
import sys; sys.path.insert(0, '$REPO_DIR')
from uav_core.scenario import Obstacle, box_sdf
print(box_sdf(Obstacle('$NAME', $X, $Y, $SX, $SY, $H)))")
gz service -s "/world/$WORLD/create" --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean \
  --timeout 3000 --req "sdf: \"$SDF\""
