# Hardware notes

## Servo buses (2-wheel XLeRobot)

From XLeRobot's `software/src/robots/xlerobot_2wheels` robot class. Use these IDs for the 2-wheel base.

| Bus | Port (LeRobot config) | Motors | IDs |
| --- | --- | --- | --- |
| Bus 1 | `port1` (default `/dev/ttyACM0`) | Left arm: shoulder pan, shoulder lift, elbow flex, wrist flex, wrist roll, gripper | 1–6 |
| | | Head motors | 7, 8 |
| Bus 2 | `port2` (default `/dev/ttyACM1`) | Right arm: shoulder pan → gripper | 1–6 |
| | | Left wheel, right wheel | 9, 10 |

- **Left and right** are as seen facing the robot's front (the wheel side): bus 1's arm should be the robot's left arm, and wheel 9 the left wheel. If the wiring differs, swap the leader arms' udev names (`/dev/leader_left` ↔ `/dev/leader_right`) so each leader drives the arm on its own side.
- Servos: Feetech STS3215, scanned at 1 Mbps.
- The wheel motors run in velocity mode. LeRobot's 2-wheel class switches them itself.
- The head servos (IDs 7, 8) are left disconnected: the head stays fixed. Their two extension cables were the reversed type (data and ground swapped) and are not used. The top head servo is dead (no LED even on its own).
- With the head disconnected, run LeRobot with `--robot.use_head=false`. This option was added locally to `XLeRobot/software/src/robots/xlerobot_2wheels/` (uncommitted change in the XLeRobot clone); without it, connecting fails with "Missing motor IDs: 7, 8".
- `/dev/ttyACM*` names can swap between boots or replugs. Use the stable names from [udev rules](#udev-rules-stable-device-names) instead

## udev rules: stable device names

Linux names USB devices `/dev/ttyACM0`, `/dev/video0`, … in plug-in order, so the boards and cameras can swap after a reboot or replug. [`hardware/udev/99-xlerobot.rules`](../hardware/udev/99-xlerobot.rules) gives each one a fixed name:

| Device | Stable name | Matched by |
| --- | --- | --- |
| Bus 1 board: left arm + head | `/dev/xlerobot_left` (LeRobot `port1`) | USB serial |
| Bus 2 board: right arm + wheels | `/dev/xlerobot_right` (LeRobot `port2`) | USB serial |
| Leader arm boards | `/dev/leader_left`, `/dev/leader_right` | USB serial (added once set up) |
| Left wrist camera (`_L` arm) | `/dev/cam_left_wrist` | Camera hub port 1 |
| Head camera | `/dev/cam_head` | Camera hub port 2 |
| Right wrist camera (`_R` arm) | `/dev/cam_right_wrist` | Camera hub port 3 |

The rules also let the `dialout` and `video` groups open the devices, stop ModemManager from probing the boards, and set the cameras to 60 Hz flicker filtering and a fixed 30 fps. **The board serials are specific to this robot**

### Install

On every computer the robot plugs into, from the repo root:

```bash
sudo cp hardware/udev/99-xlerobot.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
ls -l /dev/xlerobot_* /dev/leader_* /dev/cam_*
id -nG | grep -wE 'dialout|video'   # both needed: sudo usermod -aG dialout,video $USER, then log out and back in
```

Replug the boards in a different order: the names must still point to the same boards. `lerobot-find-cameras opencv` (lerobot env) saves a test image per camera to check each view.

### A new or different board

Plug it in **alone** and read its serial:

```bash
udevadm info --query=property --name=/dev/ttyACM0 | grep -E 'ID_VENDOR_ID|ID_MODEL_ID|ID_SERIAL_SHORT'
```

Put `ID_SERIAL_SHORT` (and vendor / model IDs if different) in that board's line of the rules file, then install again. Boards with no unique serial can match their USB port instead (`ENV{ID_PATH}`, from the same `udevadm info`), and must then always use that port

### Cameras

The kit's cameras (`05a3:9230`) all report the same serial, so the rules match their port on the USB hub that carries all three: the end of `ID_PATH` (`…-usb-0:2.3:1.0` = hub port 3). The hub can go into any port, on the workstation or the Jetson, but each camera must stay in its hub port. To check which camera is where, look at each one's view (`python tools/focus_camera.py head`, …). If a camera times out with all three streaming, use a hub with its own power supply or lower the frame rate (`CAM_FPS=20` in `training/teleop_leader.sh`).

## LeRobot calibration

[`hardware/calibration/xlerobot.json`](../hardware/calibration/xlerobot.json) is **this robot's** LeRobot calibration: all 16 servos (arms, wheels, head) for `--robot.id=xlerobot`. **Don't use it on another robot:** run `lerobot-calibrate` there instead

LeRobot reads it from its cache. On a new computer for this robot (the Jetson):

```bash
mkdir -p ~/.cache/huggingface/lerobot/calibration/robots/xlerobot_2wheels
cp hardware/calibration/xlerobot.json ~/.cache/huggingface/lerobot/calibration/robots/xlerobot_2wheels/
```

After recalibrating (`lerobot-calibrate` or `tools/calibrate_head.py` for the head), copy the new file back here, and commit it. Then, remeasure the twin offsets (`tools/read_joints.py` → `src/xlerobot_sim/config/twin_bridge.yaml`): they're only valid for the calibration they were measured with

## Base geometry (measured)

| Parameter | LeRobot default | Measured (m) |
| --- | --- | --- |
| Wheel radius | 0.05 m | 0.062 (drive test: 1.00 m commanded → about 1.0 m, no drift) |
| Wheel separation (physical, between tire centers) | 0.60 m | 0.505 (URDF, sim) |
| Wheelbase for control and odometry (effective) | | **0.524** (driver, LeRobot scripts) |
| Left wheel direction sign | -1 | -1 (verified mirrored left wheel motor) |

Effective wheelbase comes from turning on the spot with a commanded 720 degrees, wheel odometry (with 0.505 m) read 700.6° but robot turned about 675°, so 0.505 × 700.6 / 675 ≈ 0.524 m. Turning wheels scrub sideways, the casters drag, and left wheel's slight inward tilt moves its contact point outward, so the robot turns as if its wheels were wider apart. The sim keeps the physical 0.505 m (no scrub). While turning, the wheel servos also run about 2.7 % below commanded speed (straight driving at 0.10 m/s is exact); closed-loop control corrects that

## Cameras

### USB RGB cameras (3): head and both wrists

These three cameras are the policy cameras for teleoperation, recording and training.

| | |
| --- | --- |
| Model | WowRobo 2 MP USB camera module for SO-ARM100/101 (the same module for the head and both wrists) |
| Specs | 2 MP, 30 fps, UVC (no driver needed), 3 m cable ([OpenELAB listing](https://openelab.com/products/wowrobo-robotics-2mp-usb-camera)) |
| Field of view | Not published. Measured at 640 × 480: about **85° horizontal × 69° vertical** (focal length ~349 px), with no visible distortion across the middle of the image. The sim uses 69° vertical |
| Recording mode | 640 × 480, MJPG, 30 fps. MJPG keeps three cameras within USB 2.0 bandwidth |
| Names | LeRobot keys `head`, `left_wrist`, `right_wrist`; udev names `/dev/cam_head`, `/dev/cam_left_wrist`, `/dev/cam_right_wrist`; the same names in the sim |
| Head camera angle | Fixed about **55° down**, facing forward. With head disabled in LeRobot (`use_head=false`), set it with `tools/set_head.py --tilt 55`: the servos hold until the power is cut. In sim, head camera set at 55 degrees centers grippers and box at the docked table |

**How it was measured:** a ruler square to camera at a measured distance `D` (28 cm), across the middle of a 640 × 480 frame. Focal length `f` = pixels per cm along the ruler × `D` (12.46 px/cm × 28 cm = 349 px); horizontal FOV = 2·atan(320 / f), vertical FOV = 2·atan(240 / f). Use the 640 × 480 recording mode: other modes can crop the sensor

## Robot layout

**The front (+x) is the wheel side.** The arms face out over the wheels, as in XLeRobot's 0.4.0 dual-wheel release, so they reach well past the cart onto a table. "Front" and "rear" below follow this convention.

Robot dimensions from the URDF (`base_link` = wheel axle midpoint; +x forward):

| Part | Position |
| --- | --- |
| Cart body | Measured: centerline 0.12 m behind the axle; top tray front at x = +0.027 m (touches a table first when docking); top-shelf lip 0.765 m, level front to back. About 0.47 m wide |
| Shelves | Trays about 9 cm deep. Floors at about 0.14, 0.41 and 0.69 m; rim tops at about 0.23, 0.50 and 0.78 m |
| Front | The wheel side (+x). Caster swivel axes at the rear: x = −0.275 m, 0.397 m apart (measured) |
| Arm bases | On round coasters at the top shelf's front edge, facing forward over the wheels. Measured: pan axes (over the coaster pins) at x = −0.049, y = ±0.1385; base bottoms at 0.762 m |
| Head camera | About 1.18 m, on the mast just behind the arms, facing forward |
| Drive wheels | At the front (x = 0), just outside the cart's width |
