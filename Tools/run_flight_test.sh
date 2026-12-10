#!/usr/bin/env bash
# Full closed-loop test: host + PX4 SITL + scripted flight, then analysis against SIM-PX4-00x.
#   Tools/run_flight_test.sh quad [speed]
#   Tools/run_flight_test.sh plane [speed]
# Exits non-zero when the flight or one of its criteria fails.
# FLIGHT_ARGS="--pre-arm-wait 5" is passed to px4_flight_test.py.
# DIS_PORT=3000 also sends DIS Entity State PDUs to that local port and checks them (SIM-DIS-002).
set -uo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
VEH="${1:-quad}"
SPEED="${2:-1}"
BUILD="$(bash "$ROOT/Tools/build_linux.sh" | tail -1)"
LOGS="$ROOT/logs/$VEH-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$LOGS"
if [ "$VEH" = quad ]; then CFG=iris.json; AIRFRAME=22001; else CFG=aerosonde.json; AIRFRAME=22050; fi

pkill -f simcore_px4_headless 2>/dev/null; pkill -x px4 2>/dev/null; sleep 1
DIS_ARGS=""
if [ -n "${DIS_PORT:-}" ]; then
    python3 "$ROOT/Tools/dis_check.py" record "$LOGS/dis.bin" --port "$DIS_PORT" > "$LOGS/dis_record.log" 2>&1 &
    DIS_REC=$!
    DIS_ARGS="--dis 127.0.0.1:$DIS_PORT"
fi
"$BUILD/PX4Link/simcore_px4_headless" --vehicle "$ROOT/Config/vehicles/$CFG" --speed "$SPEED" \
    --log "$LOGS/truth.csv" ${HOST_ARGS:-} $DIS_ARGS > "$LOGS/host.log" 2>&1 &
HOST=$!
sleep 1
PX4_SIM_SPEED_FACTOR="$SPEED" bash "$ROOT/Tools/run_px4_sitl.sh" "$AIRFRAME" > "$LOGS/px4.log" 2>&1 &
PX4=$!
python3 "$ROOT/Tools/px4_flight_test.py" --vehicle "$VEH" --out "$LOGS/events.json" ${SCENARIO:+--scenario "$SCENARIO"} ${FLIGHT_ARGS:-} \
    --timeout-scale "$(python3 -c "print(max(1.0, 1.0/$SPEED))")" > "$LOGS/test.log" 2>&1
STATUS=$?
kill $HOST $PX4 2>/dev/null; sleep 1; kill -9 $HOST $PX4 2>/dev/null
cp -r "$HOME/px4sim-rootfs/log" "$LOGS/px4_ulog" 2>/dev/null
python3 "$ROOT/Tools/analyze_flight.py" "$LOGS"
ANALYSIS=$?
if [ -n "${DIS_PORT:-}" ]; then
    kill "$DIS_REC" 2>/dev/null; wait "$DIS_REC" 2>/dev/null
    python3 "$ROOT/Tools/dis_check.py" check "$LOGS" "$LOGS/dis.bin" || ANALYSIS=1
fi
echo "logs: $LOGS (test status $STATUS)"
# Exit status (used by the CI): without a scenario, 0 only if the flight script completed and every
# criterion of analyze_flight.py passed. With a scenario, the flight criteria do not apply (a failsafe
# landing is expected): the status is the flight script's, and run_scenarios.sh judges the scenario.
if [ -n "${SCENARIO:-}" ]; then exit "$STATUS"; fi
[ "$STATUS" -eq 0 ] && [ "$ANALYSIS" -eq 0 ]
