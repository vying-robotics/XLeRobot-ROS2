# xlerobot_description

URDF and meshes for the 2-wheel XLeRobot: differential-drive base, two SO-101 arms, wrist cameras, head pan/tilt and head camera

## FIles

| In this package | Contents |
| --- | --- |
| `urdf/xlerobot.urdf.xacro` | Robot description (adapted from upstream, see below) |
| `meshes/*.stl` | 29 STL meshes for the chassis, arms and head |
| `launch/display.launch.py` | RViz view with joint sliders |
| `rviz/display.rviz` | RViz configuration |

Description and meshes come from the XLeRobot repository, [Vector-Wangel/XLeRobot](https://github.com/Vector-Wangel/XLeRobot), commit `de51ed3` (2026-11-16)

## Frames

| Frame | Position (zero joint angles) |
| --- | --- |
| `base_footprint` | Ground, under the wheel axle midpoint (+x forward, +y left) |
| `base_link` | Wheel axle midpoint, one wheel radius above the ground |
| `chassis` | Upstream body frame: 0.15 m forward and 0.32 m above `base_link` |
| `left_wheel` / `right_wheel` | y = +0.2525 m / −0.2525 m |
| `head_camera_link` | About 1.18 m above the ground |

## Joint names vs. LeRobot motor names

URDF keeps the upstream joint names. **The `_L` / `_R` suffixes look swapped relative to the robot's own left and right**:

- `_L` chain is mounted at y = −0.11 m (robot's right) and carries `Right_Arm_Camera`;
- `_R` chain is mounted at y = +0.11 m (robot's left) and carries `Left_Arm_Camera`.

Confirm on the robot before wiring ros2_control: move a slider in RViz and compare with the physical arm.

| LeRobot motor (`xlerobot_2wheels`) | Bus / ID | URDF joint (to verify) |
| --- | --- | --- |
| `left_arm_shoulder_pan` … `left_arm_gripper` | Bus 1 / 1–6 | `Rotation_R`, `Pitch_R`, `Elbow_R`, `Wrist_Pitch_R`, `Wrist_Roll_R`, `Jaw_R` |
| `right_arm_shoulder_pan` … `right_arm_gripper` | Bus 2 / 1–6 | `Rotation_L`, `Pitch_L`, `Elbow_L`, `Wrist_Pitch_L`, `Wrist_Roll_L`, `Jaw_L` |
| `head_motor_1`, `head_motor_2` | Bus 1 / 7, 8 | `head_pan_joint`, `head_tilt_joint` |
| `base_left_wheel`, `base_right_wheel` | Bus 2 / 9, 10 | `left_wheel_joint`, `right_wheel_joint` |

## Usage

```bash
ros2 launch xlerobot_description display.launch.py  # gui:=false to set all joints at zero
```

On the workstation, run it inside the Jazzy dev container. On the host, run `xhost +local:docker` so RViz can open a window