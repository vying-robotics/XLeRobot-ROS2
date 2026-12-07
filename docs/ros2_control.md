# ros2_control on the real robot (draft, Dec 4)

Replaces `xlerobot_driver` (custom Python node on LeRobot's `xlerobot_2wheels` plugin) with a ros2_control hardware plugin, so robot runs the twin's controllers: `joint_state_broadcaster`, `arms_controller` (forward position commands, 12 joints) and `diff_drive_controller` (base velocity, odometry, TF), from `xlerobot_sim/config/controllers.yaml`.


Plan: `proposal/four-week-plan.md`, "Future work". 

Software done and tested without servos; nothing run on the robot yet.

## Design

```
arms_controller, diff_drive_controller, joint_state_broadcaster     (same controllers as twin)
        │ position / velocity command and state interfaces, URDF units (rad, rad/s)
        ▼
xlerobot_hardware/XLeRobotSystem          hardware:=real           mujoco_ros2_control   hardware:=mujoco (twin)
        │ units: URDF <-> LeRobot (twin_bridge.yaml) <-> raw ticks (LeRobot calibration)
        ▼
FeetechBus x 2 (Feetech protocol, sync read / sync write)  ──►  bus 1: left arm (1-6)   
                                                            bus 2: right arm (1-6), wheels (9, 10)
```

| Piece | File |
| --- | --- |
| Hardware plugin | `src/xlerobot_hardware/src/xlerobot_system.cpp` (+ `include/.../xlerobot_system.hpp`, `xlerobot_hardware.xml`) |
| Feetech bus and protocol | `src/xlerobot_hardware/src/feetech_bus.cpp`: packets, checksum, sign-magnitude words. Registers as rustypot's STS3215 definition (LeRobot 0.7); echo-tolerant receive (works whether or not the USB adapter echoes) |
| Unit conversions | `src/xlerobot_hardware/src/conversions.cpp`: LeRobot 0.7 `_normalize` / `_unnormalize` (DEGREES, gripper RANGE_0_100, drive mode in software as for Feetech), `xlerobot_driver` + `twin_bridge` (sign, offset, gripper angles), `xlerobot_2wheels` wheel speeds (left motor mirrored, scaling to 3000, Python rounding) |
| ros2_control block | `src/xlerobot_description/urdf/xlerobot_ros2_control.xacro`: one macro, `hardware:=mujoco` or `real`, same joints. Real joints carry bus, servo id, and LeRobot motor name |
| Twin URDF | `src/xlerobot_sim/urdf/xlerobot_mujoco.urdf.xacro` now calls macro (`hardware="mujoco"`). Expanded URDF identical to before |
| Real URDF and launch | `src/xlerobot_hardware/urdf/xlerobot_real.urdf.xacro`, `launch/real_hardware.launch.py` (robot_state_publisher, ros2_control_node at 50 Hz, the three spawners; not wired into navigation / bringup) |

Plugin lifecycle:

| Step | What it does |
| --- | --- |
| init | Reads LeRobot calibration (`~/.cache/huggingface/lerobot/calibration/robots/xlerobot_2wheels/xlerobot.json`) and `twin_bridge.yaml`. Checks each joint's bus / id / motor against them |
| configure | Opens both buses (1 Mbaud), reads every servo's model number (STS3215) |
| activate | Checks EEPROM LeRobot's configure set (arms: position mode, P/D/I 16/43/0; wheels: velocity mode) and refuses on a mismatch; writes acceleration 254 on bus 2 (RAM, as `configure_motors`). goals = present positions, wheels 0, then torque on: nothing moves |
| read | One sync read of position + velocity per bus. Arm positions to URDF radians, wheel speeds to rad/s (wheel position integrated for `diff_drive_controller`) |
| write | Arm targets clamped to ±15° (LeRobot units, grippers ±15 %) around last read, as the driver's `max_relative_target_degrees`. One sync write per bus. Wheel velocities as plugin's `_body_to_wheel_raw` |
| deactivate / shutdown | Wheels 0, torque off (arms go limp, as driver on disconnect) |

Never written: EEPROM registers (gains, modes, calibration, ids). Gains and modes are checked instead, `check_eeprom:=false` skips check.

## Tests (all without servos)

Run in `xlerobot-bimanual:jazzy-dev` image (ROS 2 Jazzy, ros2_control 4.50, Jetson's LeRobot 0.7.0):

| Test | Covers | Result (Dec 4) |
| --- | --- | --- |
| `test/test_protocol.cpp` | Packets, checksum, sign-magnitude, status parsing (garbage, bad checksum, partial) | Pass |
| `test/test_conversions.cpp` | C++ against Python stack itself on the robot's calibration: 6890 arm cases (raw → degrees / percent → URDF, and back), 425 wheel command pairs, raw → wheel speed; **bit-exact** | Pass |
| `test/test_fake_bus.cpp` | `FeetechBus` against a fake servo bus on pseudo-terminal: model number, write, sync read / write, missing servo. An echoing adapter | Pass |
| `test/test_system.cpp` | Plugin's lifecycle on two fake buses: init errors, missing servo at configure, activation holds present pose without EEPROM writes, wrong EEPROM refused, read matches Python stack, step bound, wheels, deactivate | Pass |
| `test/cm_smoke.sh` + `cm_check.py` | `real_hardware.launch.py` on fake buses (`fake_feetech_buses`): 3 controllers active, `/joint_states` (arms at mid range the twin's zero-pose offsets), an `arms_controller` command moves only Elbow_R (+0.05 rad), 0.1 m/s on `diff_drive_controller` → both wheels +1.61 rad/s (0.1 / 0.062) | Pass |
| Twin | Expanded `xlerobot_mujoco.urdf.xacro`: `<ros2_control>` block and the rest identical to main | As before |

Re-run Dec 7 after fast-forwarding the branch to main (`a43a7fd`, wheel separation 0.51 m): 22 / 22 tests and the controller-manager smoke test pass; the twin's expanded `<ros2_control>` block matches main element by element (63 elements, same order). The Jetson has every dependency (ros2_control 4.50, controllers 4.43), so the package builds there.

Commands (from repo root):

```bash
docker run --rm -v "$PWD":/wt:ro xlerobot-bimanual:jazzy-dev bash -lc '
  source /opt/ros/jazzy/setup.bash; mkdir -p /tmp/ws/src && cp -r /wt/src/xlerobot_description /wt/src/xlerobot_sim /wt/src/xlerobot_hardware /tmp/ws/src/
  cd /tmp/ws && colcon build --packages-select xlerobot_description xlerobot_sim xlerobot_hardware --cmake-args -DBUILD_TESTING=ON
  colcon test --packages-select xlerobot_hardware && colcon test-result --verbose
  source install/setup.bash && src/xlerobot_hardware/test/cm_smoke.sh build/xlerobot_hardware'
```

Fixture regeneration: `test/generate_fixture.py` (docstring has the command). It reproduces `test/fixtures/conversions.json` byte for byte with LeRobot 0.7.0

## Robot test procedure (not done: robot off)

Stop `xlerobot_driver` first (one process per serial port). Power up as `docs/hardware.md`. Keep power bank
switch at hand for steps 2–4.

1. **Torque-off read comparison:** launch with `xlerobot_driver` first and record `/joint_states` (driver names,
   radians) while moving each joint by hand through its range, arms limp. Then, the same with `real_hardware.launch.py` and torque off (a debug parameter or deactivate right after activate). Convert driver values through `twin_bridge` and compare: **< 0.1°** on every joint, grippers included. Catches sign, offset and calibration errors before anything moves
2. **Slow moves, arms clear of table:** activate (must not move), then small `arms_controller` steps per joint
   (a few degrees). Check 15° bound with a deliberate larger step. Check hold and the torque-off on deactivate
3. **Wheels lifted**: `diff_drive_controller` forward / turn / stop, direction of both wheels, `cmd_vel_timeout` stop after 0.25 s, odometry against commanded speed
4. **On the floor:** short drives, then repeat docking gate (5 / 5 docks within 1.4 cm), since odometry and TF now come from `diff_drive_controller`
5. **Leader-arm teleop** through `arms_controller`
6. **Policy check:** the skill runner's 10 trials (SmolVLA real + sim vs its 14 / 20 in E1, velocity jumps vs 150 / min)

Measure along the way: read + write time per control cycle at 1 Mbaud (decides `update_rate`, 50 Hz default; twin runs 100), and whether USB adapters echo (the bus code handles both)

## Integration not done yet

| Step | Today | With ros2_control |
| --- | --- | --- |
| Bringup / navigation launch | `xlerobot_driver` in `robot.launch.py` | `ros2_control_node` + spawners (from `real_hardware.launch.py`) |
| Base commands | twist_mux → `cmd_vel` (Twist) → driver | twist_mux → `diff_drive_controller/cmd_vel` (TwistStamped: `twist_mux` stamped output or a stamper) |
| Odometry | `xlerobot_navigation/scripts/wheel_odometry.py` from `/base_velocity` | `diff_drive_controller` odom + TF; retire `wheel_odometry.py` |
| Twin | `twin_bridge.py` maps driver topics onto the twin's controllers | Robot and twin share the controllers; retire `twin_bridge.py` |
| Policy I/O | `xlerobot_ros` on `/joint_commands` and `/joint_states` | `xlerobot_ros` on `/arms_controller/commands` (Float64MultiArray, URDF order and units) and `/joint_states` in URDF names, converting with the same joint map |
| Leader-arm teleop, Foxglove | Driver topics | `/arms_controller/commands`; Foxglove layouts' topics |
| Head servos (bus 1, ids 7–8) | `set_head.py` while nothing else runs | Not in the plugin (head disabled); `set_head.py` still needs the buses free, so set the head before launching |
| Voltage check | `tools/check_voltage.py` opens the buses | Before launch, or a plugin state interface / diagnostic later |
| Demo recording | `record_real.sh` via LeRobot, driver stopped | Same, `ros2_control_node` stopped |
