#!/usr/bin/env bash
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SCENARIO="$1"; shift
SIM_ARGS=()
if [ "$1" = "--headless" ]; then SIM_ARGS+=(--headless); shift; fi
trap '"$SCRIPT_DIR/stop_all.sh"' EXIT INT TERM
"$SCRIPT_DIR/start_sim.sh" "${SIM_ARGS[@]}" || exit 1
"$SCRIPT_DIR/run_mission.sh" "$SCENARIO" "$@"
