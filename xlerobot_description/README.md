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

**Front (+x) is the wheel side.** The arms face out over the wheels, as in XLeRobot's 0.4.0 dual-wheel release (2025-12-02). The cart and its casters are behind the axle.

| Frame | Position (zero joint angles) |
| --- | --- |
| `base_footprint` | Ground, under the wheel axle midpoint (+x forward toward the wheel side, +y left) |
| `base_link` | Wheel axle midpoint, one wheel radius above the ground |
| `chassis` | Upstream body frame (cart center), turned 180°: 0.12 m behind and 0.308 m above `base_link` (measured: top-shelf lip at 0.765 m) |
| `left_wheel` / `right_wheel` | y = +0.2525 m / −0.2525 m. Children of `base_link`, axis +y, so positive velocity drives forward |
| `Base` / `Base_2` (arm bases) | Children of `base_link`. Bottom of each base at 0.762 m above the floor (measured) |
| Arm pan axes (`Rotation_L` / `Rotation_R`) | x = −0.049 m, y = ±0.1385 m (measured: over each base coaster's pin), joint at z ≈ 0.779 m. At zero, both arms stretch straight forward |
| Cart (measured) | Top tray front at x = +0.027 m (what docks against a table), rear at −0.267 m (assumed symmetric). Caster swivel axes at x = −0.275 m, y = ±0.1985 m. Cart level, lip at 0.765 m |
| `head_camera_link` | About 1.18 m above the ground, facing forward |

## Changes from upstream

- `base_link` at the wheel axle midpoint
- Front flipped to the wheel side: chassis turned 180°, wheels re-parented to `base_link`
- Arm bases turned to face forward (upstream: sideways) and set from measurements; cart center and height measured
- Cart mesh depth scaled to the measured tray depth; collision boxes and casters set from measurements; a top-tray front wall added to the collisions
- Wrist-camera links renamed to match the sides: `Left_Arm_Camera` is on the `_L` arm

## Joint names vs. LeRobot motor names

URDF keeps the upstream joint names. With the wheel side as the front, **`_L` is on the robot's left** (y = +0.11 m) and `_R` on its right.

Whether LeRobot's `left_arm` (bus 1) is this physical left arm depends on the wiring: confirm it on the robot. Move one arm, then compare with the RViz sliders or the sim.

| LeRobot motor (`xlerobot_2wheels`) | Bus / ID | URDF joint (expected, to verify) |
| --- | --- | --- |
| `left_arm_shoulder_pan` … `left_arm_gripper` | Bus 1 / 1–6 | `Rotation_L`, `Pitch_L`, `Elbow_L`, `Wrist_Pitch_L`, `Wrist_Roll_L`, `Jaw_L` |
| `right_arm_shoulder_pan` … `right_arm_gripper` | Bus 2 / 1–6 | `Rotation_R`, `Pitch_R`, `Elbow_R`, `Wrist_Pitch_R`, `Wrist_Roll_R`, `Jaw_R` |
| `head_motor_1`, `head_motor_2` | Bus 1 / 7, 8 | `head_pan_joint`, `head_tilt_joint` |
| `base_left_wheel`, `base_right_wheel` | Bus 2 / 9, 10 | `left_wheel_joint`, `right_wheel_joint` |

## Usage

```bash
ros2 launch xlerobot_description display.launch.py  # gui:=false to set all joints at zero
```

On the workstation, run it inside the Jazzy dev container. On the host, run `xhost +local:docker` so RViz can open a window