#!/usr/bin/env bash
# Step 1, read comparison (no motion): LeRobot reference read, then plugin's reading of the same pose, per joint.
#   cd <repo root> && src/xlerobot_hardware/test/robot/read_compare.sh
HERE=src/xlerobot_hardware/test/robot
source /opt/ros/jazzy/setup.bash
source install/setup.bash
PYTHONPATH=src/xlerobot_hardware/scripts:${PYTHONPATH:-} python3 $HERE/read_reference.py || exit 1
$HERE/with_plugin.sh $HERE/compare_reads.py "$@"
