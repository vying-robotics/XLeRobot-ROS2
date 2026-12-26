#!/usr/bin/env bash
# Smoke test of default servo path without servos (docs/ros2_control.md):
#   1. robot.launch.py (hardware default: ros2_control) on fake buses, safety:=false (no lidar):
#      controllers, twist_mux -> stamper -> diff_drive_controller, /odom, driver's topics
#      (ros2_control_default_check.py)
#   2. robot.launch.py mock_hardware:=true: driver's mock, no controller manager
#   3. leader_follower.launch.py: mock_hardware:=true -> driver's mock; use_driver:=false -> neither
#   Run from a sourced workspace with xlerobot_hardware built with tests (fake_feetech_buses in its build dir):
#   test/ros2_control_default_smoke.sh <build dir of xlerobot_hardware>
set -uo pipefail
BUILD="${1:?build dir of xlerobot_hardware (has fake_feetech_buses)}"
HERE="$(cd "$(dirname "$0")" && pwd)"
FIXTURE="$HERE/../../xlerobot_hardware/test/fixtures/conversions.json"
TMP="$(mktemp -d)"
FAIL=0
stop() {   # a process group (each launch runs under setsid): Ctrl-C, up to 10 s, then TERM, then KILL
  kill -INT -- "-$1" 2>/dev/null
  for _ in $(seq 50); do kill -0 -- "-$1" 2>/dev/null || return 0; sleep 0.2; done
  kill -TERM -- "-$1" 2>/dev/null; sleep 3; kill -KILL -- "-$1" 2>/dev/null; return 0
}
LEFTOVER="ros2_control_node|xlerobot_driver|twin_bridge.py|fake_feetech_buses|leader_arms_publisher"
if pgrep -f "$LEFTOVER" > /dev/null; then   # left from an earlier run: they'd answer on the same topics and buses
    echo "already running, stop them first:"; pgrep -af "$LEFTOVER" | cut -c1-120; exit 1
fi
trap 'for g in $(jobs -p); do stop "$g"; done; rm -rf "$TMP"' EXIT
started() {   # launch log -> executables launch started ("[INFO] [<exe>-<n>]: process started"), one per line
  sed -n 's/^\[INFO\] \[\(.*\)-[0-9]*\]: process started.*/\1/p' "$1" | sort -u
}   # (from the log, not `ros2 node list`: daemon still lists the previous launch's nodes)

echo "== 1. default path on fake buses"
python3 -c "import json, sys; json.dump(json.load(open(sys.argv[1]))['calibration'], open(sys.argv[2], 'w'))" \
    "$FIXTURE" "$TMP/calibration.json"
setsid "$BUILD/fake_feetech_buses" "$TMP/bus1" "$TMP/bus2" &
FAKE=$!
for _ in $(seq 50); do [ -e "$TMP/bus2" ] && break; sleep 0.1; done
setsid ros2 launch xlerobot_navigation robot.launch.py safety:=false port1:="$TMP/bus1" port2:="$TMP/bus2" \
    calibration_file:="$TMP/calibration.json" > "$TMP/default.log" 2>&1 &
LAUNCH=$!
if ! python3 "$HERE/ros2_control_default_check.py"; then
    FAIL=1; echo "--- launch log"; tail -40 "$TMP/default.log"
fi
stop "$LAUNCH"; stop "$FAKE"

echo "== 2. robot.launch.py mock_hardware:=true"
setsid ros2 launch xlerobot_navigation robot.launch.py mock_hardware:=true safety:=false > "$TMP/mock.log" 2>&1 &
LAUNCH=$!
sleep 8; stop "$LAUNCH"
EXES="$(started "$TMP/mock.log")"
if grep -q "^xlerobot_driver$" <<< "$EXES" && ! grep -q "^ros2_control_node$" <<< "$EXES"; then
    echo "PASS: driver's mock, no controller manager ($(tr '\n' ' ' <<< "$EXES"))"
else
    FAIL=1; echo "FAIL: started $(tr '\n' ' ' <<< "$EXES")"; tail -20 "$TMP/mock.log"
fi

echo "== 3. leader_follower.launch.py"
for args in "mock_hardware:=true" "use_driver:=false mock_hardware:=true"; do
    # shellcheck disable=SC2086 # two words of launch arguments
    setsid ros2 launch xlerobot_bringup leader_follower.launch.py $args > "$TMP/lf.log" 2>&1 &
    LAUNCH=$!
    sleep 8; stop "$LAUNCH"
    EXES="$(started "$TMP/lf.log")"
    driver=$(grep -c "^xlerobot_driver$" <<< "$EXES"); cm=$(grep -c "^ros2_control_node$" <<< "$EXES")
    want_driver=$([ "$args" = "mock_hardware:=true" ] && echo 1 || echo 0)
    if [ "$driver" = "$want_driver" ] && [ "$cm" = 0 ]; then
        echo "PASS ($args): driver $driver, controller manager $cm"
    else
        FAIL=1; echo "FAIL ($args): driver $driver (want $want_driver), controller manager $cm"; tail -20 "$TMP/lf.log"
    fi
done
[ "$FAIL" = 0 ] && echo "ALL PASS" || { echo "SOME FAILED"; exit 1; }
