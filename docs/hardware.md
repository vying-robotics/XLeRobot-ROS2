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
- `/dev/ttyACM*` names can swap between boots or replugs. Use the stable names from [udev rules](#udev-rules-stable-names-for-the-servo-boards) instead.

## udev rules: stable names for the servo boards

Linux names USB serial devices `/dev/ttyACM0`, `/dev/ttyACM1`, … in the order they are plugged in, so the left and right boards can swap after a reboot or replug. A udev rule gives each board a fixed name based on its USB serial number.

| Board | Stable name |
| --- | --- |
| Bus 1: left arm + head | `/dev/xlerobot_left` |
| Bus 2: right arm + wheels | `/dev/xlerobot_right` |
| Left leader arm | `/dev/leader_left` |
| Right leader arm | `/dev/leader_right` |

Set this up on every computer the boards plug into.

### 1. Read each board's IDs

Plug in **one board only**, then:

```bash
ls /dev/ttyACM*
udevadm info --query=property --name=/dev/ttyACM0 | grep -E 'ID_VENDOR_ID|ID_MODEL_ID|ID_SERIAL_SHORT|ID_PATH='
```

Write down `ID_VENDOR_ID`, `ID_MODEL_ID` and `ID_SERIAL_SHORT`, and label the board. Unplug it and repeat for each board.

If two boards report the same serial, or none (some cheap USB-serial chips have no unique serial), use the port-based rule in step 2 instead.

### 2. Create the rules file

```bash
sudo nano /etc/udev/rules.d/99-xlerobot.rules
```

Paste this, replacing the vendor ID, product ID and serials with your values from step 1:

```
# XLeRobot servo boards. 1a86/55d3 is an example (WCH CH343 USB-serial chip): use your own IDs.
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d3", ATTRS{serial}=="SERIAL_LEFT",         SYMLINK+="xlerobot_left",  GROUP="dialout", MODE="0660", ENV{ID_MM_DEVICE_IGNORE}="1"
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d3", ATTRS{serial}=="SERIAL_RIGHT",        SYMLINK+="xlerobot_right", GROUP="dialout", MODE="0660", ENV{ID_MM_DEVICE_IGNORE}="1"
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d3", ATTRS{serial}=="SERIAL_LEADER_LEFT",  SYMLINK+="leader_left",    GROUP="dialout", MODE="0660", ENV{ID_MM_DEVICE_IGNORE}="1"
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d3", ATTRS{serial}=="SERIAL_LEADER_RIGHT", SYMLINK+="leader_right",   GROUP="dialout", MODE="0660", ENV{ID_MM_DEVICE_IGNORE}="1"
```

- `GROUP="dialout", MODE="0660"`: users in the `dialout` group can open the boards, so no more `sudo chmod 666` after each replug.
- `ENV{ID_MM_DEVICE_IGNORE}="1"`: stops ModemManager from probing the boards, which can block `/dev/ttyACM*` for a few seconds after plug-in.

**Port-based alternative** (when serials are missing or identical): match the physical USB port with the `ID_PATH` value from step 1. Each board must then always go into the same USB port.

```
SUBSYSTEM=="tty", ENV{ID_PATH}=="pci-0000:00:14.0-usb-0:1.2:1.0", SYMLINK+="xlerobot_left", GROUP="dialout", MODE="0660", ENV{ID_MM_DEVICE_IGNORE}="1"
```

### 3. Apply and check

```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
ls -l /dev/xlerobot_* /dev/leader_*
```

Each name should point to a `ttyACM` device. Unplug and replug the boards in a different order: the names must still point to the right boards.

### 4. Permissions

Check that you are in the `dialout` group:

```bash
id -nG | grep -w dialout
```

If not: `sudo usermod -aG dialout $USER`, then log out and back in.

### 5. Use the stable names

- LeRobot (2-wheel config): `port1` = `/dev/xlerobot_left`, `port2` = `/dev/xlerobot_right`.
- Leader arms: `/dev/leader_left` and `/dev/leader_right` for teleoperation.
- ROS 2: use the same names in the ros2_control hardware configuration.

## udev rules: cameras

USB cameras appear as `/dev/video0`, `/dev/video1`, … in plug-in order, and each one creates **two** nodes: the first carries images, the second only metadata. A udev rule gives each camera's image node a fixed name.

| Camera | Stable name |
| --- | --- |
| Head | `/dev/cam_head` |
| Left wrist (`_L` arm) | `/dev/cam_left_wrist` |
| Right wrist (`_R` arm) | `/dev/cam_right_wrist` |

### 1. Read each camera's IDs

Plug in **one camera only**, then:

```bash
v4l2-ctl --list-devices                       # sudo apt install v4l-utils if missing
udevadm info --query=property --name=/dev/video0 | grep -E 'ID_VENDOR_ID|ID_MODEL_ID|ID_SERIAL=|ID_SERIAL_SHORT|ID_PATH='
v4l2-ctl -d /dev/video0 --list-formats-ext    # check 640x480 MJPG 30 fps is listed
```

Identical camera modules often report the same serial or none. Then match the physical USB port (`ID_PATH`) instead, and always plug each camera into the same port (the same hub port, if you use a hub).

### 2. Add to the rules file

```bash
sudo nano /etc/udev/rules.d/99-xlerobot.rules
```

The kit's cameras (`05a3:9230`) all report the same serial, `USB2.0_CAM1`. Keep the three on one USB hub that travels with the robot, each in its own hub port, and match the **hub port number** at the end of `ID_PATH` (`…-usb-0:2.3:1.0` = hub port 3). Here: head = hub port 2, left wrist = 1, right wrist = 3. The hub can then go into any port, on the workstation or the Jetson:

```
# Cameras: ATTR{index}=="0" picks the image node, not the metadata node. RUN sets 60 Hz flicker filtering
# (power_line_frequency=1 for 50 Hz mains) and a fixed 30 fps, so the frame rate doesn't drop in dim light
SUBSYSTEM=="video4linux", ATTR{index}=="0", ENV{ID_VENDOR_ID}=="05a3", ENV{ID_MODEL_ID}=="9230", ENV{ID_PATH}=="*-usb-0:*.2:1.0", SYMLINK+="cam_head",        GROUP="video", MODE="0660", RUN+="/usr/bin/v4l2-ctl -d $devnode -c power_line_frequency=2 -c exposure_dynamic_framerate=0"
SUBSYSTEM=="video4linux", ATTR{index}=="0", ENV{ID_VENDOR_ID}=="05a3", ENV{ID_MODEL_ID}=="9230", ENV{ID_PATH}=="*-usb-0:*.1:1.0", SYMLINK+="cam_left_wrist",  GROUP="video", MODE="0660", RUN+="/usr/bin/v4l2-ctl -d $devnode -c power_line_frequency=2 -c exposure_dynamic_framerate=0"
SUBSYSTEM=="video4linux", ATTR{index}=="0", ENV{ID_VENDOR_ID}=="05a3", ENV{ID_MODEL_ID}=="9230", ENV{ID_PATH}=="*-usb-0:*.3:1.0", SYMLINK+="cam_right_wrist", GROUP="video", MODE="0660", RUN+="/usr/bin/v4l2-ctl -d $devnode -c power_line_frequency=2 -c exposure_dynamic_framerate=0"
```

To tell identical cameras apart, plug them in one at a time, or grab a frame from each and check its view. Cameras with unique serials can match `ATTRS{serial}` instead, so any port works.

### 3. Apply and check

```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
ls -l /dev/cam_*
id -nG | grep -w video            # if missing: sudo usermod -aG video $USER, then log out and back in
lerobot-find-cameras opencv       # in the lerobot env; saves a test image per camera
```

Check each saved image shows the view its name says. If a camera times out with all three running, move it to a different USB controller or lower the frame rate (`CAM_FPS=20` in `training/teleop_leader.sh`).

## Base geometry (measured)

| Parameter | LeRobot default | Measured (m) |
| --- | --- | --- |
| Wheel radius | 0.05 m | 0.062 |
| Wheel separation | 0.60 m | 0.505 |
| Left wheel direction sign | -1 | -1 (verified mirrored left wheel motor) |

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
