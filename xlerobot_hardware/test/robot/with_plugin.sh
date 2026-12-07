#!/usr/bin/env bash
# Run one robot test against real servos: launch real_hardware.launch.py (activation holds present pose, nothing moves),
# run test script, then set the hardware inactive (torque off, arms limp) and stop.
# Prints the control-loop overruns.
#   cd <repo root> && src/xlerobot_hardware/test/robot/with_plugin.sh src/xlerobot_hardware/test/robot/arm_moves.py [launch args]
# Needs: workspace built (install/), xlerobot_driver, and anything else on servo buses stopped, tmux.
SCRIPT=${1:?test script}; shift
source /opt/ros/jazzy/setup.bash
source install/setup.bash
if fuser -s /dev/xlerobot_left /dev/xlerobot_right 2> /dev/null || pgrep -f "[r]os2_control_node" > /dev/null; then
  echo "something else holds the servo buses (driver, recording, another test): stop it first"; exit 1
fi
LOG=$(mktemp /tmp/ros2_control_test_XXXX.log)
# tmux: a launch started in the background of a script ignores Ctrl-C
tmux new-session -d -s ros2_control_test "source /opt/ros/jazzy/setup.bash; source install/setup.bash; ros2 launch xlerobot_hardware real_hardware.launch.py $* > $LOG 2>&1"
for _ in $(seq 60); do
  sleep 1
  [ "$(ros2 control list_controllers 2>/dev/null | grep -c ' active')" -ge 3 ] && break
done
python3 "$SCRIPT"
ros2 control switch_controllers --deactivate arms_controller diff_drive_controller > /dev/null 2>&1
ros2 control set_hardware_component_state XLeRobotSystem inactive > /dev/null 2>&1   # torque off
sleep 1
tmux send-keys -t ros2_control_test C-c
for _ in $(seq 20); do sleep 1; pgrep -f "[r]os2_control_node" > /dev/null || break; done
tmux kill-session -t ros2_control_test 2> /dev/null
echo "control-loop overruns: $(grep -c 'Overrun might occur' "$LOG")   (launch log: $LOG)"
