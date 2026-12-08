#!/usr/bin/env bash
# Starts PX4 SITL (no simulator of its own) so that it connects to our host on TCP 4560.
#   Tools/run_px4_sitl.sh 22001      # px4simue5_iris (none_iris + our GNSS latency)
#   Tools/run_px4_sitl.sh 22050      # px4simue5_aerosonde (Config/px4/airframes)
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
AUTOSTART="${1:-22001}"
B="$PX4_DIR/build/px4_sitl_default"
# Our airframes are copied next to PX4's own (rcS looks them up by id in this directory).
cp "$ROOT"/Config/px4/airframes/* "$B/etc/init.d-posix/airframes/" 2>/dev/null || true
WORK="${PX4_WORK_DIR:-$HOME/px4sim-rootfs}"
rm -rf "$WORK" && mkdir -p "$WORK"   # fresh parameters and logs for every run: reproducible
cd "$WORK"
export PX4_SYS_AUTOSTART="$AUTOSTART"
exec "$B/bin/px4" -d "$B/etc" -s etc/init.d-posix/rcS -w "$WORK"
