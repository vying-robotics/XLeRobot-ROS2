#!/usr/bin/env bash
# Controller manager smoke test without servos: fake buses, real_hardware.launch.py on them, controllers checked
#   Run from a sourced workspace with xlerobot_hardware built with tests (fake_feetech_buses next to its tests):
#   test/cm_smoke.sh <build dir of xlerobot_hardware>
set -euo pipefail
BUILD="${1:?build dir of xlerobot_hardware (has fake_feetech_buses)}"
HERE="$(cd "$(dirname "$0")" && pwd)"
TMP="$(mktemp -d)"
trap 'kill $(jobs -p) 2>/dev/null || true; wait 2>/dev/null || true; rm -rf "$TMP"' EXIT

python3 -c "import json, sys; json.dump(json.load(open(sys.argv[1]))['calibration'], open(sys.argv[2], 'w'))" \
    "$HERE/fixtures/conversions.json" "$TMP/calibration.json"
"$BUILD/fake_feetech_buses" "$TMP/bus1" "$TMP/bus2" &
for _ in $(seq 50); do [ -e "$TMP/bus2" ] && break; sleep 0.1; done
ros2 launch xlerobot_hardware real_hardware.launch.py port1:="$TMP/bus1" port2:="$TMP/bus2" \
    calibration_file:="$TMP/calibration.json" > "$TMP/launch.log" 2>&1 &
if ! python3 "$HERE/cm_check.py"; then
    echo "--- launch log"; tail -40 "$TMP/launch.log"; exit 1
fi
