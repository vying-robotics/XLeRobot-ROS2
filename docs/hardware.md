# Hardware notes

Script paths `servo/…`, `camera/…`, `nav/…` are in xlerobot-tools repo. This robot's own files (calibration, udev rules, map) are in its profile package `butler_bringup`.

## Servo buses (2-wheel XLeRobot)

From XLeRobot's `software/src/robots/xlerobot_2wheels` robot class. Use these IDs for the 2-wheel base.

| Bus | Port (LeRobot config) | Motors | IDs |
| --- | --- | --- | --- |
| Bus 1 | `port1` (default `/dev/ttyACM0`) | Left arm: shoulder pan, shoulder lift, elbow flex, wrist flex, wrist roll, gripper | 1–6 |
| | | Head motors | 7, 8 |
| Bus 2 | `port2` (default `/dev/ttyACM1`) | Right arm: shoulder pan → gripper | 1–6 |
| | | Left wheel, right wheel | 9, 10 |

- **Left and right** are as seen facing the robot's front (wheel side): bus 1's arm should be robot's left arm, and wheel 9 left wheel. If wiring differs, swap the leader arms' udev names (`/dev/leader_left` ↔ `/dev/leader_right`) so each leader drives the arm on its own side.
- Servos: Feetech STS3215, scanned at 1 Mbps.
- Wheel motors run in velocity mode. LeRobot's 2-wheel class switches them itself.
- Head servos (ID 7 pan, ID 8 tilt) are connected on bus 1 but **not controlled by LeRobot**: head camera stays fixed about 55° down
    - `servo/calibrate_head.py` calibrates them (stored with robot's calibration)
    - `servo/set_head.py --tilt 55` points head and leaves the servos holding until servo power is cut.
- LeRobot runs with `--robot.use_head=false`, which keeps the head out of observations and actions. That option comes from the XLeRobot fork ([vying-robotics/XLeRobot](https://github.com/vying-robotics/XLeRobot/tree/bimanual-fixes), branch `bimanual-fixes`, commit `ff24b72`, in `software/src/robots/xlerobot_2wheels/`); upstream XLeRobot doesn't have it. The LeRobot plugin (`software/plugins/lerobot_robot_xlerobot_2wheels`) links to that folder, so install the plugin from a clone of the fork on that branch (editable, as on the Jetson), not from upstream (Vector-Wangel/XLeRobot). The ROS 2 driver's bundled robot class has the same option (`use_head: false` in `driver.yaml`).
- `/dev/ttyACM*` names can swap between boots or replugs. Use stable names from [udev rules](#udev-rules-stable-device-names) instead

## Wiring and power

Everything runs from one USB-C power bank: UGREEN Nexode 48000 mAh / 300 W (LiFePO4)

Power bank placed on bottom shelf, Jetson on middle shelf: one USB-C power cable runs between them. Two USB cable runs from Jetson to two hubs serving the servo boards and cameras 

```
                         ┌─ IN/OUT3  USB-C 140 W ─ Jetson AGX Orin (USB-C power input, PD 20 V)
 Power bank (300 W) ─────┼─ OUT4     USB-C 100 W ─ USB-C→DC cable, 12 V ─ left servo board
                         |                                                  (bus 1: left arm + head)
                         ├─ OUT5     USB-C 100 W ─ USB-C→DC cable, 12 V ─ right servo board
                         |                                                  (bus 2: right arm + wheels)
                         └─ OUT1     USB-A 22.5 W ─ camera USB hub (power input)

 Jetson USB ─ left servo board, right servo board (data) ─ camera hub (data: head, left wrist, right wrist)
```

| Bank port | Rating (from the bank's label) | Feeds |
| --- | --- | --- |
| IN/OUT3 (USB-C) | 140 W; power bank's **only charging input** | Jetson, into the USB-C power input |
| OUT4 (USB-C) | 100 W: 20 V ⎓ 5 A, **12 V ⎓ 3 A** | Left servo board via a USB-C-to-DC (5.5 × 2.1 mm, center +) 12 V cable |
| OUT5 (USB-C) | 100 W: 20 V ⎓ 5 A, **12 V ⎓ 3 A** | Right servo board, same cable type |
| OUT1 (USB-A) | 22.5 W | Camera hub power (needed: without it camera fails) |
| OUT2 (USB-A) | 22.5 W | Lidar power |

**Servo power: 12 V straight from the bank.** USB-C-to-DC cables ask the bank for 12 V (USB-C PD), which the STS3215 servos need. Never feed a servo board 15 or 20 V. At 12 V a bank port gives at most 3 A (36 W) per board. In testing (holding both arms straight out, gripper stalls, wheels spinning; `servo/power_check.py` on battery) both boards stayed at 12.0 V with no dropouts.

**Order**
- Power up, **with battery switched off**:
    1. Plug in servo boards', camera hub's and lidar's USB data cables into Jetson
    2. Plug in power cables into battery: 
        - OUT1: camera hub
        - OUT2: lidar
        - IN/OUT3: Jetson
        - OUT4: Left servo board
        - OUT5: Right servo board
    3. **Then switch battery on**: every port negotiates output once, together
    4. Check servo supply: `python3 <xlerobot-tools>/servo/check_voltage.py` (both follower boards ~12 V); `teleop_leader.sh` and `record_real.sh` run it too
    5. Set the head again (`servo/set_head.py --tilt 55`): loses its hold whenever servos lose power
- **Never plug or unplug anything on the bank while it runs the robot.** The battery renegotiates every port when a device is connected
- Power down:
    1. Support the arms (they go limp)
    2. Shut the Jetson down (`sudo poweroff`, wait for its LED to go off)
    3. Then unplug servo power and the camera hub. The DC plugs can stay in the servo boards.
- Plug or unplug the servo boards' data cables only with servo power off.

**Charging:** only through IN/OUT3, shut Jetson down and charge with the robot off

## udev rules: stable device names

Linux names USB devices `/dev/ttyACM0`, `/dev/video0`, … in plug-in order, so the boards and cameras can swap after a reboot or replug. [`hardware/udev/99-xlerobot.rules.template`](../hardware/udev/99-xlerobot.rules.template) gives each one a fixed name (fill in your boards' serials, this robot's filled-in copy is in its profile, `butler_bringup/udev/`):

| Device | Stable name | Matched by |
| --- | --- | --- |
| Bus 1 board: left arm + head | `/dev/xlerobot_left` (LeRobot `port1`) | USB serial |
| Bus 2 board: right arm + wheels | `/dev/xlerobot_right` (LeRobot `port2`) | USB serial |
| Leader arm boards | `/dev/leader_left`, `/dev/leader_right` | USB serial (added once set up) |
| Left wrist camera (`_L` arm) | `/dev/cam_left_wrist` | Camera hub port 1 |
| Head camera | `/dev/cam_head` | Camera hub port 2 |
| Right wrist camera (`_R` arm) | `/dev/cam_right_wrist` | Camera hub port 3 |

The rules also let `dialout` and `video` groups open the devices, stop ModemManager from probing the boards, and set cameras to 60 Hz flicker filtering and a fixed 30 fps. **Board serials are specific to this robot**

### Install

On every computer the robot plugs into (here with this robot's copy, from butler workspace's `src/`):

```bash
sudo cp butler_bringup/udev/99-xlerobot.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
ls -l /dev/xlerobot_* /dev/leader_* /dev/cam_*
id -nG | grep -wE 'dialout|video'   # both needed: sudo usermod -aG dialout,video $USER, then log out/in
```

Replug the boards in a different order: names must still point to the same boards. `lerobot-find-cameras opencv` (lerobot env) saves a test image per camera to check each view.

### A new or different board

Plug it in **alone** and read its serial:

```bash
udevadm info --query=property --name=/dev/ttyACM0 | grep -E 'ID_VENDOR_ID|ID_MODEL_ID|ID_SERIAL_SHORT'
```

Put `ID_SERIAL_SHORT` (and vendor / model IDs if different) in that board's line of the rules file, then install again. Boards with no unique serial can match their USB port instead (`ENV{ID_PATH}`, from the same `udevadm info`), and must then always use that port

### Cameras

The kit's cameras (`05a3:9230`) all report the same serial, so rules match their port on the USB hub that carries all three: the end of `ID_PATH` (`…-usb-0:2.3:1.0` = hub port 3). The hub can go into any port, on workstation or Jetson, but each camera must stay in its hub port. To check which camera is where, look at each one's view (`python xlerobot-tools camera/focus_camera.py head`, …). If a camera times out with all three streaming, use a hub with its own power supply or lower frame rate (`CAM_FPS=20` in `training/teleop_leader.sh`).

## LeRobot calibration

`butler_bringup/calibration/xlerobot.json` (robot profile) is **this robot's** LeRobot calibration: all 16 servos (arms, wheels, head) for `--robot.id=xlerobot`. **Don't use it on another robot:** run `lerobot-calibrate` there instead

LeRobot reads it from its cache. On a new computer for this robot (the Jetson):

```bash
mkdir -p ~/.cache/huggingface/lerobot/calibration/robots/xlerobot_2wheels
cp butler_bringup/calibration/xlerobot.json ~/.cache/huggingface/lerobot/calibration/robots/xlerobot_2wheels/
```

After recalibrating (`lerobot-calibrate` or `servo/calibrate_head.py` for the head), copy the new file into `butler_bringup/calibration/`, and commit it. Then, remeasure the twin offsets (`servo/read_joints.py` → `xlerobot_hardware/config/twin_bridge.yaml`): they're only valid for the calibration they were measured with

## Base geometry (measured)

| Parameter | LeRobot default | Measured (m) |
| --- | --- | --- |
| Wheel radius | 0.05 m | 0.062 (drive test: 1.00 m commanded → about 1.0 m, no drift) |
| Wheel separation (physical, between tire centers) | 0.60 m | 0.51 (measured; URDF, sim) |
| Wheelbase for control and odometry (effective) | | **0.518** (driver, LeRobot scripts) |
| Left wheel direction sign | -1 | -1 (verified mirrored left wheel motor) |

Effective wheelbase comes from turning on the spot with a commanded 720 degrees, wheel odometry with 0.524 m, a 360° turn read 350.3° on odometry for about 355° real, so 0.524 × 350.3 / 355 ≈ 0.518 m. Turning wheels scrub sideways and the casters drag, so the robot turns as if its wheels were wider apart. 

The sim keeps the physical 0.51 m (no scrub)

Re-measured with the front casters removed, on ros2_control, real angle from lidar scan matching (`xlerobot-tools/nav/turn720.py`): 720° left 0.5159 m, right 0.5178 m (mean 0.517 m), so 0.518 stays

While turning, wheel servos also run about 2.7 % below commanded speed (straight driving at 0.10 m/s is exact); closed-loop control corrects that

## Cameras

### USB RGB cameras (3): head and both wrists

These three cameras are the policy cameras for teleoperation, recording, and training.

| | |
| --- | --- |
| Model | WowRobo 2 MP USB camera module for SO-ARM100/101 (same module for the head and both wrists) |
| Specs | 2 MP, 30 fps, UVC (no driver needed), 3 m cable ([OpenELAB listing](https://openelab.com/products/wowrobo-robotics-2mp-usb-camera)) |
| Field of view | Not published. Measured at 640 × 480: about **85° horizontal × 69° vertical** (focal length ~349 px), with no visible distortion across middle of the image. The sim uses 69° vertical |
| Recording mode | 640 × 480, MJPG, 30 fps. MJPG keeps three cameras within USB 2.0 bandwidth |
| Names | LeRobot keys `head`, `left_wrist`, `right_wrist`; udev names `/dev/cam_head`, `/dev/cam_left_wrist`, `/dev/cam_right_wrist`; same names in the sim |
| Head camera angle | Fixed about **55° down**, facing forward. With head disabled in LeRobot (`use_head=false`), set it with `servo/set_head.py --tilt 55`: servos hold until the power is cut. In sim, head camera set at 55 degrees centers grippers and box at the docked table |

**How it was measured:** a ruler square to camera at a measured distance `D` (28 cm), across the middle of a 640 × 480 frame. Focal length `f` = pixels per cm along the ruler × `D` (12.46 px/cm × 28 cm = 349 px); horizontal FOV = 2·atan(320 / f), vertical FOV = 2·atan(240 / f). Use the 640 × 480 recording mode: other modes can crop the sensor

## Robot layout

**The front (+x) is the wheel side.** The arms face out over the wheels, as in XLeRobot's 0.4.0 dual-wheel release, so they reach well past the cart onto a table. "Front" and "rear" below follow this convention.

Robot dimensions from the URDF (`base_link` = wheel axle midpoint; +x forward):

| Part | Position |
| --- | --- |
| Cart body | Measured: centerline 0.12 m behind the axle; top tray front at x = +0.027 m (touches a table first when docking); top-shelf lip 0.765 m, level front to back. About 0.47 m wide |
| Shelves | Trays about 9 cm deep. Floors at about 0.14, 0.41 and 0.69 m; rim tops at about 0.23, 0.50 and 0.78 m |
| Battery | Power bank (1.86 kg) in the bottom shelf |
| Jetson | Jetson AGX Orin on the middle shelf |
| Front | The wheel side (+x). Caster swivel axes at the rear: x = −0.275 m, 0.397 m apart (measured) |
| Arm bases | On round coasters at the top shelf's front edge, facing forward over the wheels. Measured: pan axes (over the coaster pins) at x = −0.049, y = ±0.1385; base bottoms at 0.762 m |
| Head camera | About 1.18 m, on the mast just behind the arms, facing forward |
| Drive wheels | At the front (x = 0), just outside the cart's width |
