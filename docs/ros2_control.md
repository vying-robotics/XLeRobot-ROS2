# ros2_control on the real robot

`xlerobot_hardware` is a ros2_control hardware plugin for XLeRobot's Feetech servos. It lets the real robot run the twin's controllers (`xlerobot_hardware/config/controllers.yaml`), replacing the Python `xlerobot_driver`. It is the default servo path: `robot.launch.py` and `leader_follower.launch.py` start it unless `hardware:=driver` (fallback), and `mock_hardware:=true` always takes the driver's mock:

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
| read / write | One sync read and one sync write per bus per cycle. Arm targets limited to ±15° from the last reading. Every `health_every` cycles (25) one extra sync read of the servo health registers on one bus, buses alternating: each bus once a second at 50 Hz |
| deactivate | Wheels stop, torque off (arms go limp) |

The plugin never writes the servos' stored settings (gains, modes, calibration, ids).

**Servo health.** Besides position and velocity, every joint exports `load` (% of max torque, signed), `voltage` (V), `temperature` (°C), `status` (the servo's error bits, 0 = none) and `current` (A), read at a low rate (registers 60-70, one bus per health read). `joint_state_broadcaster` publishes them on `/dynamic_joint_states`. `/joint_states` keeps position and velocity only. Hardware parameter `health_every` (xacro, default 25; 0 = off, no extra interfaces). A failed health read only warns (first and every 50th), it never fails the control read. Scales: voltage as `check_voltage.py` (0.1 V per step), load (0.1 % per step, direction at bit 10), and current (6.5 mA per step) from Feetech's STS memory table.

**Driver topics.** The policy (`xlerobot_ros`), skill runner and leader-arm teleop speak `xlerobot_driver`'s topics. `driver_topics:=true` (on whenever `robot.launch.py` or `leader_follower.launch.py` run with `hardware:=ros2_control`) adds `twin_bridge` (`xlerobot_hardware/scripts`): `joint_commands` → `arms_controller`, and the driver's `joint_states` (driver names and units) and `base_velocity` back at 30 Hz, so they run unchanged. The plugin's URDF-named states then move to `/joint_state_broadcaster/joint_states`: with both on `/joint_states`, the extra traffic slowed the policy's inference about 4× (pauses between action chunks ~4 s instead of ~1 s).

## Starting it

| What | ros2_control (default) | Driver (fallback) |
| --- | --- | --- |
| Navigation stack | `butler_bringup/scripts/nav_up.sh` (its `robot.launch.py`) | `HARDWARE=driver nav_up.sh` / `robot.launch.py hardware:=driver` |
| Skills without navigation | `butler_bringup/scripts/run_hardware.sh` (`real_hardware.launch.py driver_topics:=true`) | `run_driver.sh` |
| Leader-arm teleop | `leader_follower.launch.py` | `leader_follower.launch.py hardware:=driver` |
| Twin (MuJoCo takes `joint_commands`) | `leader_follower.launch.py use_driver:=false` (neither starts) | same |
| No hardware (TF tree, safety checks) | `robot.launch.py mock_hardware:=true` (the driver's mock) | same |

With `driver_topics:=true` (always, from `robot.launch.py`, `leader_follower.launch.py`, and `run_hardware.sh`), skill runner and `xlerobot_ros` see the driver's topics, so nothing above them changes.

- **One process per bus.** `ros2_control_node` (or the driver) holds both buses while it runs. The voltage check, demo recording, DAgger, LeRobot rollouts, and leader teleop through LeRobot open them themselves: stop it first. The butler scripts (`training/_tools.sh` `buses_free`, used by `nav_up.sh`, `run_hardware.sh`, `run_driver.sh` and training scripts) refuse to start while another process holds a bus and name it.
- **Head.** The head servos (bus 1, ids 7-8) aren't in the plugin: set the head (`head_servo_align.py`, `set_head.py`) before starting; bus 1 is held while it runs.
- **Odometry.** `diff_drive_controller` publishes `/odom` (remapped) and `odom` → `base_footprint` unless `ekf:=true` (then EKF owns the TF); `wheel_odometry.py` isn't started.

## Software tests (no servos)

From the repo root, in the Jazzy dev image:

```bash
docker run --rm -v "$PWD":/wt:ro xlerobot-ros2:jazzy-dev bash -lc '
  source /opt/ros/jazzy/setup.bash; mkdir -p /tmp/ws/src && cp -r /wt /tmp/ws/src/xlerobot-ros2
  cd /tmp/ws && colcon build --cmake-args -DBUILD_TESTING=ON
  colcon test --packages-select xlerobot_hardware && colcon test-result --verbose
  source install/setup.bash && src/xlerobot-ros2/xlerobot_hardware/test/cm_smoke.sh build/xlerobot_hardware'
```

Covers: the servo protocol, conversions bit-exact against the Python stack on the robot's calibration (6,890 arm and
425 wheel cases), the bus against a fake servo bus, the plugin lifecycle, and the full launch on fake buses
(`cm_smoke.sh`). Fixture: `test/generate_fixture.py` regenerates `test/fixtures/conversions.json`.

Default path end to end (build `xlerobot_navigation`, `xlerobot_bringup`, `xlerobot_teleop` too; `twist_mux` from apt): `xlerobot_navigation/test/ros2_control_default_smoke.sh build/xlerobot_hardware`. On fake buses it checks `robot.launch.py`'s controllers, a `cmd_vel_ui` command through twist_mux and the stamper to `diff_drive_controller`, `/odom` moving forward and the driver's topics; then `mock_hardware:=true` (driver's mock, no controller manager) and `leader_follower.launch.py` (`mock_hardware:=true`: driver's mock; `use_driver:=false`: neither).

## Robot test procedure

**Before you start**

- Build the workspace on the robot; run everything from the workspace root (the folder with `install/`)
- Stop `xlerobot_driver` and anything else using the servo buses (the scripts refuse to start otherwise)
- Power up as in `docs/hardware.md`; keep the power bank switch within reach (switching it off stops everything)
- The calibration is found like LeRobot does (`HF_LEROBOT_HOME`, else `HF_HOME/lerobot`); export `HF_HOME` if yours isn't
  in `~/.cache/huggingface`

Each robot script runs through `test/robot/with_plugin.sh`: it launches the plugin (holding the present pose), runs the
test, then turns torque off and stops, printing the control-loop overruns.

| Step | Setup | Command (`T=src/xlerobot-ros2/xlerobot_hardware/test/robot`) | Pass |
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

## Robot check after switching (default path)

Before first session on the default path: robot docked, on battery, supervised; bank switch within reach; head set; nothing else on the buses (`buses_free` says so).

| Check | How | Pass |
| --- | --- | --- |
| Bus guard | Start `run_hardware.sh`, then `run_driver.sh` in another window | The second refuses and names the first |
| Voltage | `check_voltage.py --no-leaders` with everything stopped | 12 V on both buses (refuses while a bus is held) |
| Head | `head_servo_align.py tidy_v2` before starting | Aligned; unchanged after the stack runs |
| Docking | `nav_up.sh`, then 5 × undock → across the room → dock, `xlerobot-tools/docking/dock_err.py` after each | 5 / 5 within 1.4 cm |
| Straight and turn | 1 m drive along a tape measure, a 90° turn on the spot | Within ~2 cm and a few degrees |
| Map loop | Every room of the map and back to dock by voice or Foxglove | AMCL holds, docks first time |
| Leader teleop | `leader_follower.launch.py`, slow then normal moves | Same as driver or smoother |
| Skill runner | `run_hardware.sh` + runner on the live profile, 8 trials of a live skill at its demo layouts | Within live model's last score |
| Servo health | `ros2 topic echo /dynamic_joint_states --once` with the stack running | Voltages as `check_voltage.py` reads them, temperatures plausible; at rest, load and current near 0; pushing a held joint one way then the other flips load's sign |
| Fallback | `HARDWARE=driver nav_up.sh` and `run_driver.sh` once | Both still work |

## Open questions (needs robot)

- **Joint speeds.** Arm velocity states use LeRobot's degree scale (360 / 4095 per step) and the grippers report 0: fine for `joint_state_broadcaster`, but check them before any controller uses velocities.
- **Bus cycle time / update rate.** 50 Hz ran without overruns, 100 Hz is untried. Measure per-cycle read + write time with navigation stack, skill runner, and both ZEDs running (loaded case); only if it limits the rate, consider moving wheels to a third bus.

## Later: retiring the adapters (design notes)

The default path keeps the robot-proven adapters. Retiring them, once the checks above pass:

- **`twin_bridge` (driver topics).** `xlerobot_ros` would command `/arms_controller/commands` (URDF order and radians) and read URDF `/joint_states` itself, with the same LeRobot ↔ URDF maths (`twin_bridge.yaml`); policies and datasets stay in LeRobot units (degrees, gripper percent), so conversion moves into `xlerobot_ros`, not into the models. Then URDF states can go back to `/joint_states` (no driver-named copy). Leader teleop: `leader_follower` would publish to controller directly. Keep `hardware:=driver` working until policy check passes on the new path.
- **`wheel_odometry.py`.** Already unused on the ros2_control path (`diff_drive_controller` publishes `/odom`); remove it with the driver path, not before.
- **The stamper.** Stays while twist_mux and Nav2 publish plain `Twist`; drop it only if whole stack moves to stamped velocities.
- **Head and voltage.** Optional: head servos as position interfaces on bus 1. Bus voltage is a state interface now (servo health): a voltage check reading `/dynamic_joint_states` would let it run without stopping the stack.
