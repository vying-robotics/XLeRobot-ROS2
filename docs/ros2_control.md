# ros2_control on the real robot

`xlerobot_hardware` is a ros2_control hardware plugin for XLeRobot's Feetech servos. It lets the real robot run the twin's
controllers (`xlerobot_hardware/config/controllers.yaml`), replacing the Python `xlerobot_driver`:

- `joint_state_broadcaster`: `/joint_states` (URDF names, radians)
- `arms_controller`: 12 arm joints, position commands on `/arms_controller/commands`
- `diff_drive_controller`: base velocity on `/diff_drive_controller/cmd_vel` (TwistStamped), odometry + TF

## How it fits together

```
arms_controller, diff_drive_controller, joint_state_broadcaster      (same controllers as the twin)
        │ URDF units (rad, rad/s)
        ▼
XLeRobotSystem (hardware:=real)                      mujoco_ros2_control (hardware:=mujoco, twin)
        │ URDF ↔ LeRobot units (twin_bridge.yaml) ↔ raw ticks (LeRobot calibration)
        ▼
FeetechBus × 2 ──► bus 1: left arm (ids 1–6)      bus 2: right arm (ids 1–6), wheels (ids 9, 10)
```

| Piece | Where (`src/`) |
| --- | --- |
| Plugin | `xlerobot_hardware/src/xlerobot_system.cpp` |
| Servo protocol | `xlerobot_hardware/src/feetech_bus.cpp` (STS3215 registers as in LeRobot 0.7) |
| Unit conversions | `xlerobot_hardware/src/conversions.cpp` (same maths and rounding as LeRobot + `xlerobot_driver` + `twin_bridge`) |
| ros2_control block | `xlerobot_description/urdf/xlerobot_ros2_control.xacro` (one macro for twin and robot) |
| Real robot URDF + launch | `xlerobot_hardware/urdf/xlerobot_real.urdf.xacro`, `xlerobot_hardware/launch/real_hardware.launch.py` |
| Real-robot overrides | `xlerobot_hardware/config/real_robot.yaml` (see notes below) |

What the plugin does in each lifecycle step:

| Step | Does |
| --- | --- |
| init | Loads the LeRobot calibration and `twin_bridge.yaml`; checks every joint's bus, id and motor |
| configure | Opens both buses (1 Mbaud), checks every servo answers as an STS3215 |
| activate | Checks the gains and modes LeRobot set (refuses on a mismatch), sets goals = present positions, torque on: **nothing moves** |
| read / write | One sync read and one sync write per bus per cycle; arm targets limited to ±15° from the last reading |
| deactivate | Wheels stop, torque off (arms go limp) |

The plugin never writes the servos' stored settings (gains, modes, calibration, ids).

**Driver topics.** The policy (`xlerobot_ros`), skill runner and leader-arm teleop speak `xlerobot_driver`'s topics. `driver_topics:=true` (on whenever `robot.launch.py` or `leader_follower.launch.py` run with `hardware:=ros2_control`) adds `twin_bridge` (`xlerobot_hardware/scripts`): `joint_commands` → `arms_controller`, and the driver's `joint_states` (driver names and units) and `base_velocity` back at 30 Hz, so they run unchanged. The plugin's URDF-named states then move to `/joint_state_broadcaster/joint_states`: with both on `/joint_states`, the extra traffic slowed the policy's inference about 4× (pauses between action chunks ~4 s instead of ~1 s).

## Software tests (no servos)

From the repo root, in the Jazzy dev image:

```bash
docker run --rm -v "$PWD":/wt:ro xlerobot-bimanual:jazzy-dev bash -lc '
  source /opt/ros/jazzy/setup.bash; mkdir -p /tmp/ws/src && cp -r /wt/src/xlerobot_description /wt/src/xlerobot_sim /wt/src/xlerobot_hardware /tmp/ws/src/
  cd /tmp/ws && colcon build --packages-select xlerobot_description xlerobot_sim xlerobot_hardware --cmake-args -DBUILD_TESTING=ON
  colcon test --packages-select xlerobot_hardware && colcon test-result --verbose
  source install/setup.bash && src/xlerobot_hardware/test/cm_smoke.sh build/xlerobot_hardware'
```

Covers: the servo protocol, conversions bit-exact against the Python stack on the robot's calibration (6,890 arm and
425 wheel cases), the bus against a fake servo bus, the plugin lifecycle, and the full launch on fake buses
(`cm_smoke.sh`). Fixture: `test/generate_fixture.py` regenerates `test/fixtures/conversions.json`.

## Robot test procedure

**Before you start**

- Build the workspace on the robot; run everything from the repo root
- Stop `xlerobot_driver` and anything else using the servo buses (the scripts refuse to start otherwise)
- Power up as in `docs/hardware.md`; keep the power bank switch within reach (switching it off stops everything)
- The calibration is found like LeRobot does (`HF_LEROBOT_HOME`, else `HF_HOME/lerobot`); export `HF_HOME` if yours isn't
  in `~/.cache/huggingface`

Each robot script runs through `test/robot/with_plugin.sh`: it launches the plugin (holding the present pose), runs the
test, then turns torque off and stops, printing the control-loop overruns.

| Step | Setup | Command (`T=src/xlerobot_hardware/test/robot`) | Pass |
| --- | --- | --- | --- |
| 1. Read comparison (no motion) | Arms at rest; repeat after moving pans, wrist rolls, grippers by hand and propping a forearm | `$T/read_compare.sh` | Every joint < 0.1° from the LeRobot reference |
| 2. Arm moves | Arms at rest, clear of everything | `$T/with_plugin.sh $T/arm_moves.py` | Each joint follows a 3° step (residual ≤ 2°), 25° wrist-roll step reached, 5 s hold within 1° |
| 3. Wheels lifted | Base on blocks, wheels free; tape mark on each tyre | `$T/with_plugin.sh $T/wheels_lifted.py` | Wheel speeds as expected, forward / left turn in the right direction, stop < 0.5 s after the last command |
| 4. Floor + docking | Robot at dock, on battery power, supervised | `ros2 launch xlerobot_navigation robot.launch.py hardware:=ros2_control` + localization, docking, UI as usual; a 1 m drive and a 90° turn against a tape measure, then 5 × undock → across room → dock, `xlerobot-tools/docking/dock_err.py` after each | Drive within ~2 cm, turn within a few degrees; 5 / 5 docks within 1.4 cm (driver: mean 1.2 cm) |
| 5. Leader-arm teleop | Leader arms connected; followers at rest, leaders in the same pose | `ros2 launch xlerobot_bringup leader_follower.launch.py hardware:=ros2_control` | Same feel as with driver (same movement with both) |
| 6. Policy check | Docked, bucket scene as in E1 | `ros2 launch xlerobot_hardware real_hardware.launch.py driver_topics:=true` instead of driver, then the skill runner as usual; 10 `place_bucket` trials (SmolVLA real + sim) | Close to E1 performance |

## Notes from robot tests

- **Turning:** `config/real_robot.yaml` sets `wheel_separation_multiplier: 1.016` for real robot only (effective
  wheelbase 0.518 m from turn tests in `docs/hardware.md`, measured geometry 0.51 m); it scales commands and odometry. When turning on the spot wheel servos deliver ~2 % less speed than commanded (straight driving is exact)
- **Grippers** don't respond to very small steps (3°); 15° works
- **Timing:** 50 Hz runs without overruns (read + write fit in 20 ms); 100 Hz is untried. Controller manager warns that real-time scheduling isn't permitted; harmless at 50 Hz
- **Bus acceleration:** bus 2 (right arm, wheels) gets acceleration 254 as LeRobot sets it; bus 1 (left arm) keeps power-on 0 (no ramp), same as in all recorded data
