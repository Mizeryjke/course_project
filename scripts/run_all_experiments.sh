#!/usr/bin/env bash
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
SIM=(); EXTRA=()
while [ $# -gt 0 ]; do
  case "$1" in
    --headless) SIM+=(--headless); shift ;;
    --sign) EXTRA+=(--sign "$2"); shift 2 ;;
    *) echo "Unknown option: $1"; exit 2 ;;
  esac
done
STAMP="$(date +%Y%m%d_%H%M)"
"$SCRIPT_DIR/run_experiment.sh" T1 "${SIM[@]}" --name "${STAMP}_T1" "${EXTRA[@]}"
"$SCRIPT_DIR/run_experiment.sh" T2 "${SIM[@]}" --name "${STAMP}_T2" "${EXTRA[@]}"
"$SCRIPT_DIR/run_experiment.sh" T3 "${SIM[@]}" --name "${STAMP}_T3" "${EXTRA[@]}"
"$SCRIPT_DIR/run_experiment.sh" T4 "${SIM[@]}" --name "${STAMP}_T4" "${EXTRA[@]}"
"$SCRIPT_DIR/run_experiment.sh" T6 "${SIM[@]}" --name "${STAMP}_T6" "${EXTRA[@]}"
for scenario in T5 T5O; do
  for margin in 0.6 0.7 0.8; do
    "$SCRIPT_DIR/run_experiment.sh" "$scenario" "${SIM[@]}" --margin "$margin" \
      --name "${STAMP}_${scenario}_m${margin}" "${EXTRA[@]}"
  done
done
python3 "$REPO_DIR/tools/analyze_runs.py" --prefix "$STAMP"
