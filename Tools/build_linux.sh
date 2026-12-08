#!/usr/bin/env bash
# Builds SimCore, PX4Link and the tests out of tree (ext4 build directory is much faster than /mnt/d).
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BUILD="${BUILD_DIR:-$HOME/px4sim-build}"
cmake -S "$ROOT" -B "$BUILD" -G Ninja -DCMAKE_BUILD_TYPE=Release >/dev/null
cmake --build "$BUILD"
echo "$BUILD"
