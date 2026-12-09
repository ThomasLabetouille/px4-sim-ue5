#!/usr/bin/env bash
# Runs fault scenarios and scores them.
#   Tools/run_scenarios.sh [SPEED] [Config/scenarios/S0*.json ...]   (default: all, x2)
set -uo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SPEED="${1:-2}"; shift || true
FILES=("$@")
[ ${#FILES[@]} -eq 0 ] && FILES=("$ROOT"/Config/scenarios/S*.json)
OUT="$ROOT/logs/scenarios-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$OUT"
for F in "${FILES[@]}"; do
    VEH=$(python3 -c "import json,sys;print(json.load(open(sys.argv[1]))['vehicle'])" "$F")
    ARGS=$(python3 -c "import json,sys;print(json.load(open(sys.argv[1])).get('host_args',''))" "$F")
    echo "=== $(basename "$F") ($VEH)"
    SCENARIO="$F" HOST_ARGS="$ARGS" bash "$ROOT/Tools/run_flight_test.sh" "$VEH" "$SPEED" > /dev/null 2>&1
    LAST="$(ls -td "$ROOT"/logs/"$VEH"-*/ | head -1)"
    python3 "$ROOT/Tools/analyze_scenario.py" "$LAST" "$F" | head -1
    echo "$LAST $F" >> "$OUT/runs.txt"
done
python3 "$ROOT/Tools/aggregate_scenarios.py" "$OUT"
