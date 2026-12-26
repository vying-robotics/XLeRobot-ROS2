# xlerobot_navigation

Navigation for XLeRobot's differential-drive base: sensors (RPLIDAR A2M12, two ZED X Minis), wheel odometry, and SLAM mapping with slam_toolbox

## Build (on Jetson, from the workspace root)

```bash
source /opt/ros/jazzy/setup.bash
source ~/sllidar_ws/install/setup.bash  # lidar driver (Slamtec sllidar_ros2)
source ~/zed_ws/install/setup.bash      # ZED cameras (zed.launch.py, and ekf:=true)
colcon build --symlink-install --packages-up-to xlerobot_navigation
source install/setup.bash
```

`sllidar_ros2` and `zed_wrapper` are not in `package.xml`: they aren't available through rosdep and are built from source in `~/sllidar_ws` (github.com/Slamtec/sllidar_ros2) and `~/zed_ws` (zed-ros2-wrapper on ZED SDK 5.6)

## Launch files

| Launch | Starts |
| --- | --- |
| `lidar.launch.py` | RPLIDAR on `/dev/rplidar` at 256000 baud via Slamtec's `sllidar_ros2`, Sensitivity mode → `/scan` (frame `lidar_link`, 10 Hz, 1800 beams). Also `/scan_filtered` (robot's own cart masked; default `filter:=true`) with robot masked (`config/lidar_filter.yaml`) |
| `zed.launch.py` | Both ZEDs by serial number: `zed_front` (4 mm, 53676806) and `zed_rear` (2.2 mm, 56608510, starts 10 s later). `front:=false` / `rear:=false` start one. Their own tracking and TF are off (`config/zed_override.yaml`); images and depth are published at 960 × 600 |
| `robot.launch.py` | Servo buses through the ros2_control plugin by default (docs/ros2_control.md: its robot_state_publisher, controllers, `diff_drive_controller` odometry on `/odom`, `odom` → `base_footprint`; `hardware:=driver`: xlerobot_driver, robot_state_publisher and wheel odometry as before; `mock_hardware:=true`: the driver's mock) and twist_mux; the sensor mounts are in the URDF (`xlerobot_description`, measured poses and notes there). Arms aren't commanded. `mock_hardware:=true` runs without hardware |
| `mapping.launch.py` | `robot.launch.py` + `lidar.launch.py` + slam_toolbox (online async, `config/slam_toolbox.yaml`). Maps from `/scan_filtered` (robot masked) by default; `filter:=false` uses the raw `/scan` |

TF tree: `map` → `odom` (slam_toolbox) → `base_footprint` (wheel odometry) → `base_link` → URDF links, `lidar_link`,
`zed_front_camera_link`, `zed_rear_camera_link` → ZED frames (from each camera's own robot_state_publisher).

## Build a map

1. Power up as in `docs/hardware.md` (all cables in with the bank off, then bank on), arms resting, grippers empty
2. Start mapping with one of:
   - Foxglove: `ros2 launch xlerobot_navigation mapping.launch.py`, `ros2 launch xlerobot_ui ui.launch.py`, then layout's Teleop panel
   - Keyboard: 
      1. `ros2 launch xlerobot_navigation mapping.launch.py`
      2. `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_ui`
         - Press `z` / `c` a few times first to slow to about 0.15 m/s and 0.5 rad/s
3. Drive slowly through every room and back to the start, so the loop closes
   - Foxglove: hold an arrow to drive
   - Keyboard: hold a key to drive (`i` forward, `,` back, `j` / `l` turn). Releasing it stops the wheels within 0.25 s (driver's `cmd_vel_timeout`), `k` stops at once. Expect a short stutter when a key is first pressed (keyboard repeat delay)
4. In second terminal:
    1. `mkdir -p ~/maps`
    2. `ros2 run nav2_map_server map_saver_cli -f ~/maps/home`
    3. Copy `home.yaml` and `home.pgm` into your robot profile package's `maps/` (this robot: `butler_bringup`)

Watch from workstation in RViz: Fixed Frame `map`, displays Map `/map`, LaserScan `/scan`, TF

## Velocity commands (twist_mux)

The stamper to `diff_drive_controller` (or, with `hardware:=driver`, the driver) listens on `cmd_vel`.
twist_mux (`xlerobot_bringup/config/twist_mux.yaml`, started by `robot.launch.py`) feeds it through the collision
monitor: `twist_mux -> cmd_vel_mux -> collision_monitor -> cmd_vel`. With `safety:=false`, twist_mux publishes
`cmd_vel` directly.

Inputs by priority: `cmd_vel_stop` (skills Stop, 255) > `cmd_vel_ui` (Foxglove arrows, keyboard teleop, 90) > `cmd_vel_nav` (Nav2 controller, behaviors, docking, 10)

A quiet input (0.5 s) hands over to the next, so Foxglove or keyboard can take over from Nav2 at any time

## Safety layer 1: lidar proximity stop

`robot.launch.py safety:=true` (default) starts Nav2's collision monitor (`config/collision_monitor.yaml`) between twist_mux and mobile base, so it limits every velocity source: Nav2, docking, Foxglove arrows, keyboard.

| Direction of travel | Slow to 30 % | Stop |
| --- | --- | --- |
| Forward | obstacle within 0.45 m of front caster bar | within 0.25 m, robot's own width |
| Backward | within 0.45 m of back caster bar | within 0.25 m, robot's own width |
| Every other motion, turning in place included | approach: slowed so a collision of the footprint (no margin) stays at least 1 s away | at contact |

- **Zones cover only direction of travel:** stop zone as wide as robot (58 cm); slow zone 1 cm wider a side; a 66 cm doorway no longer slows robot and lets it through.
- **Doors (`nav_skills.py`; places file: `door_names`, `door_<name>` [x_out, y_out, x_in, y_in], `door_<name>_region` [xmin, ymin, xmax, ymax]):** go_to across a door passes two points on its axis (navigate_through_poses), and dock from inside leaves through them first, so robot crosses straight and centered and turns only clear of a threshold ramp. No doors configured: unchanged.
- **Approach footprint treated as robot footprint:** Nav2 counts points already inside it as a collision now and holds every direction. Lidar mask covers the footprint's front edge too (`config/lidar_filter.yaml`, `max_x` 0.09: docking reference table leg reaches x 0.08 when docked).
- **Lidar must run** (`lidar.launch.py`, mask on by default) whenever base is driven: monitor reads `/scan_filtered` (robot's own cart masked, needed because approach polygon is robot body); with none for 1 s, base stops.
- **Low obstacles:** scan plane is 26 cm up; behind robot only things above ~30 cm were seen. Bench tests without the lidar: `safety:=false`.
- **Docking exception:** docking's final approach drives up to workbench. `nav_skills.py` switches the monitor off (`/collision_monitor/toggle`) once docking reaches staging pose, and back on when docking ends or on Stop. The drive to staging pose and undocking stay guarded. Docking started outside `nav_skills.py` stays guarded, so it stops short of workbench.
- **Zones in Foxglove:** `/collision_monitor/stop_zone` (orange), `/collision_monitor/slow_zone` (yellow), shown with footprint in map panel of a robot profile's Foxglove layout: boxes ahead or behind while driving (approach polygon, `/collision_monitor/footprint`, guards turns). State: `/collision_monitor_state`
- **Check without hardware** (fake scans, all cases incl. docking): with `robot.launch.py mock_hardware:=true` and `nav_skills.py` running, `python3 test/safety_check.py`

### Safety layer 2: people and animals (`people:=true`)

- `zed.launch.py detect:=true`: ZED SDK people/animal detection on both ZEDs (`config/zed_override_detect.yaml`: MULTI_CLASS_BOX_MEDIUM`, people >= 70%, animals >= 60%, other classes off, object tracking off)
- `robot.launch.py people:=true` (with `safety:=true`): `scripts/people_guard.py` turns detections into collision monitor's `people` point cloud (base_footprint, through TF); zones `people_slow` (30%) and `people_stop` read only that source; lidar zones read only the scan.
   - In direction of travel, as the lidar zones: driving forward, slow when a person detected within 0.75 m ahead and stop within 0.5 m; reversing, the same behind; turning in place, octagons round the turning centre (stop when a person within ~0.7 m, slow ~1.0 m; the footprint sweeps 0.42 m).
   - People beside robot don't affect straight driving.
   - At ~0.5 m in front or at the sides a running arm skill is stopped (not behind robot; `stop_arms_rear` to include it) (`skills/stop_skill`: runner ends run and glides arms home).
   - Status for the planner on `safety/people`, by distance all round ("clear", "slow: person 0.8 m front", "stop: animal 0.4 m rear").
- Fail-safe: no detections from a ZED within 1 s -> no cloud -> monitor's source timeout stops the base
  ("stop: detection silent (zed_rear)").
- Check without hardware: `robot.launch.py mock_hardware:=true people:=true`, then `python3 test/people_check.py` (fake detections on both ZEDs); geometry: `python3 -m pytest test/test_people_guard.py`. Needs `ros-jazzy-zed-msgs`. Run separate containers with separate `ROS_DOMAIN_ID`s (one Docker network = one ROS graph)

- **While docked:** nav_skills pauses rear ZED's detection (`/zed_rear/zed_node/enable_obj_det`; base can't move, rear detections never stop the arms): rear ZED 87 -> 46 % CPU. people_guard reports "hold: rear detection paused (docked)" and still withholds the cloud. Undock turns it back on and waits until people_guard reports every camera live (refused after 10s). Front ZED stays on: it guards the arms, feeds the EKF's gyro and sees the dock tag. `rear_detection_service:=""` turns the pause off.
- **TF:** people_guard caches each camera's transform to base_footprint after first lookup and then stops listening to /tf (ZEDs are fixed to the base; `cache_tf:=false` otherwise)
