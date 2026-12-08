#!/usr/bin/env bash
# Step 1, read comparison (no motion): LeRobot reference read, then plugin's reading of the same pose, per joint.
#   cd <workspace root> && src/xlerobot-ros2/xlerobot_hardware/test/robot/read_compare.sh
HERE="$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
PYTHONPATH="$HERE/../../scripts:${PYTHONPATH:-}" python3 "$HERE/read_reference.py" || exit 1
"$HERE/with_plugin.sh" "$HERE/compare_reads.py" "$@"
