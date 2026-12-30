# xlerobot-ros2

2-wheel XLeRobot for the ROS 2 Jazzy platform: two SO-101 arms and a differential-drive base. It provides a servo driver, ros2_control plugin, leader-arm teleop, Nav2 navigation with docking, Foxglove operator UI, and a skill runner for LeRobot policies.

Robot-specific values live in a profile package: calibration, udev rules, map, places, dock, and skills. The platform ships generic defaults and takes those files as launch arguments. For an example, see `butler_bringup` in [xlerobot-butler](https://github.com/vying-robotics/xlerobot-butler).

| Repo | Role |
| --- | --- |
| **xlerobot-ros2** (this) | Platform |
| [xlerobot-sim](https://github.com/vying-robotics/xlerobot-sim) | MuJoCo twin and task scenes (needs this repo) |
| [xlerobot-butler](https://github.com/vying-robotics/xlerobot-butler) | A project on top: robot profile and training scripts, with a `butler.repos` workspace |
| [xlerobot-tools](https://github.com/vying-robotics/xlerobot-tools) | Standalone diagnostic scripts (servos, cameras, navigation, docking) |

## Packages

| Package | Contents |
| --- | --- |
| `xlerobot_description` | URDF/xacro: base, two SO-101 arms, head, cameras, lidar, and ZED mounts. Shared ros2_control macro |
| `xlerobot_driver` | ROS 2 driver owning both servo boards through LeRobot: `joint_states`, `joint_commands`, `joint_trajectory`, `cmd_vel` (adapted from [XLeRobot-ROS2](https://github.com/Raibek885/XLeRobot-ROS2)) |
| `xlerobot_hardware` | ros2_control plugin for the Feetech STS3215 servos (arms and wheels), in LeRobot's units; controllers, joint map (`config/twin_bridge.yaml`), twin bridge |
| `xlerobot_bringup` | `leader_follower.launch.py`; driver and twist_mux configs |
| `xlerobot_teleop` | Leader-arm teleop: `leader_arms_publisher`, `leader_follower` relay |
| `xlerobot_navigation` | Odometry (EKF), mapping (slam_toolbox), localization (AMCL), Nav2, AprilTag docking, navigation skills |
| `xlerobot_policy` | Skill runner: LeRobot policies as a ROS 2 action, recording every run |
| `xlerobot_interfaces` | `RunSkill` action, `SkillRun` status, `LabelRun` service |
| `xlerobot_ui` | Foxglove bridge launch and layouts: map, cameras, teleop, skill buttons |

Servos (arms and base) run through ros2_control plugin by default (`xlerobot_hardware`, `docs/ros2_control.md`), with `xlerobot_driver`'s topics kept for the skill runner and teleop. `hardware:=driver` (in `robot.launch.py` and `leader_follower.launch.py`) goes back to `xlerobot_driver`; `mock_hardware:=true` always uses the driver's mock.

| Folder | Contents |
| --- | --- |
| `docs/` | Reference hardware build (`hardware.md`), ros2_control integration and tests, skill runner design |
| `docker/` | Jazzy dev container for a workstation |
| `hardware/udev/` | Template for stable device names (servo boards by serial, cameras by hub port) |

## Software

Both machines run **ROS 2 Jazzy**, so packages and messages match everywhere.

| Machine | OS | ROS 2 | How |
| --- | --- | --- | --- |
| Jetson AGX (robot) | JetPack 7.2 (Ubuntu 24.04) | Jazzy | Native apt packages |
| Workstation (RTX 5090) | Ubuntu 26.04 | Jazzy | Docker dev container (`docker/`) |

### Robot software (Jetson)

Installed outside this repo (rosdep can't install these):

| Piece | Version | Used for |
| --- | --- | --- |
| JetPack | 7.2.0 (L4T 39.2.0), apt-pinned: 7.2.x upgrades pull in a newer CUDA / TensorRT | OS, CUDA 13.2 |
| PyTorch | 2.14.1 + torchvision 0.29.1, `cu132` wheel index | policies on the GPU |
| LeRobot | 0.7.0 (`dataset,feetech,smolvla,deepdiff-dep` extras) in system Python, plus XLeRobot plugins (fork [vying-robotics/XLeRobot](https://github.com/vying-robotics/XLeRobot/tree/bimanual-fixes), branch `bimanual-fixes`) installed editable (`pip install --user --break-system-packages -e`). The 2-wheel driver needs the fork's command hold (commit `cdbfcd4`) for remote inference | arms, recording, policies |
| ZED Link Duo driver | 1.5.0 for L4T 39.2.0 | GMSL2 capture card |
| ZED SDK | 5.6.0 for L4T 39.2 (skip its Python packages: keeps numpy 2.2.6) | ZED X Mini cameras |
| zed-ros2-wrapper | commit `37ec24d`, own workspace, Release build | ZED ROS 2 topics |
| sllidar_ros2 | commit `3430009`, own workspace | RPLIDAR A2M12 |
| foxglove-sdk | 0.25 (`pip`) | live view while recording |
| eclipse-zenoh, msgpack | 1.10.2, 1.2.4 (`pip`; LeRobot's `remote` extra) | policies served from the workstation GPU |

Everything else (Nav2, docking, AprilTag, twist_mux, foxglove_bridge, ...) comes from the packages' `package.xml`
through rosdep. Source order: `/opt/ros/jazzy`, the sllidar and ZED workspaces, then this workspace.

## Build

Clone into a colcon workspace's `src/`, alone or next to xlerobot-sim and a robot profile:

```bash
mkdir -p ~/xlerobot_ws/src && cd ~/xlerobot_ws/src
git clone https://github.com/vying-robotics/xlerobot-ros2.git
cd ~/xlerobot_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

Repo also works as a workspace by itself: its packages sit at root, and `build/`, `install/` and `log/` are git-ignored. Workstation's dev container uses it that way. Inside container, this repo folder appears as `/ws`. It's the same folder, not a copy, so edits and build output show up on both sides:

```bash
cd xlerobot-ros2
xhost +local:docker                                   # once per login, for RViz
docker compose -f docker/compose.yaml run --rm dev    # builds image on first run
colcon build --symlink-install                        # inside container
```

`colcon test` runs every package's tests, lint included (shared settings: `ament_flake8.ini`, `ruff.toml`)

## Hardware

- XLeRobot with a 2-wheel differential-drive base and two SO-101 follower arms
- Cameras: RGB head camera and two RGB wrist cameras; two ZED X Mini; RPLIDAR A2M12
- Compute: Jetson AGX on robot; RTX 5090 workstation for training

Reference build: [`docs/hardware.md`](docs/hardware.md).
