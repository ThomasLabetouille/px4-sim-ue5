#!/usr/bin/env bash
# Runs fault scenarios and scores them.
#   Tools/run_scenarios.sh [SPEED] [Config/scenarios/S0*.json ...]   (default: all, x2)
# Exits non-zero when at least one scenario fails.
set -uo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SPEED="${1:-2}"; shift || true
FILES=("$@")
[ ${#FILES[@]} -eq 0 ] && FILES=("$ROOT"/Config/scenarios/S*.json)
OUT="$ROOT/logs/scenarios-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$OUT"
FAILED=0
for F in "${FILES[@]}"; do
    VEH=$(python3 -c "import json,sys;print(json.load(open(sys.argv[1]))['vehicle'])" "$F")
    ARGS=$(python3 -c "import json,sys;print(json.load(open(sys.argv[1])).get('host_args',''))" "$F")
    echo "=== $(basename "$F") ($VEH)"
    SCENARIO="$F" HOST_ARGS="$ARGS" bash "$ROOT/Tools/run_flight_test.sh" "$VEH" "$SPEED" > /dev/null 2>&1
    LAST="$(ls -td "$ROOT"/logs/"$VEH"-*/ | head -1)"
    TWIN=""
    if python3 -c "import json,sys;sys.exit(0 if json.load(open(sys.argv[1])).get('twin') else 1)" "$F"; then
        # Same seed and schedule, no fault: the twin flight the criteria compare with.
        TF="$OUT/$(basename "$F" .json)_twin.json"
        python3 -c "import json,sys;s=json.load(open(sys.argv[1]));s.update(id=s['id']+'_twin',faults=[],criteria=[],info=[],twin=False);json.dump(s,open(sys.argv[2],'w'),indent=1)" "$F" "$TF"
        echo "    twin flight"
        SCENARIO="$TF" HOST_ARGS="$ARGS" bash "$ROOT/Tools/run_flight_test.sh" "$VEH" "$SPEED" > /dev/null 2>&1
        TWIN="$(ls -td "$ROOT"/logs/"$VEH"-*/ | head -1)"
    fi
    python3 "$ROOT/Tools/analyze_scenario.py" "$LAST" "$F" $TWIN > "$OUT/last.txt" 2>&1 || FAILED=$((FAILED + 1))
    head -1 "$OUT/last.txt"
    echo "$LAST $F" >> "$OUT/runs.txt"
done
python3 "$ROOT/Tools/aggregate_scenarios.py" "$OUT"
echo "scenarios: $OUT ($FAILED failed)"
[ "$FAILED" -eq 0 ]
