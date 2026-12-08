#!/usr/bin/env bash
# Repeats the closed-loop flight with realistic sensors over several seeds, then aggregates the reports.
#   Tools/monte_carlo.sh quad 2 2 3 4 5 6      (vehicle, speed factor, seeds...)
# Seed 1 is the development seed (used while writing the analysis); verification uses other seeds.
set -uo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
VEH="$1"; SPEED="$2"; shift 2
OUT="$ROOT/logs/montecarlo-$VEH-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$OUT"
for SEED in "$@"; do
    echo "=== $VEH seed $SEED ==="
    HOST_ARGS="--seed $SEED ${EXTRA_HOST_ARGS:-}" bash "$ROOT/Tools/run_flight_test.sh" "$VEH" "$SPEED" | tail -1
    LAST="$(ls -td "$ROOT"/logs/"$VEH"-*/ | head -1)"
    echo "$LAST" >> "$OUT/runs.txt"
done
python3 "$ROOT/Tools/aggregate_runs.py" "$OUT"
