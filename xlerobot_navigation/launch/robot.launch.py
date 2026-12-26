"""Robot for navigation: URDF (robot_state_publisher), servo buses + twist_mux, odometry (odom -> base_footprint).
    Sensor mounts (lidar_link, zed_*_camera_link) are in URDF (xlerobot_description)

    ros2 launch xlerobot_navigation robot.launch.py                      # real robot, ros2_control, through twist_mux
    ros2 launch xlerobot_navigation robot.launch.py hardware:=driver     # xlerobot_driver instead (fallback)
    ros2 launch xlerobot_navigation robot.launch.py mock_hardware:=true  # no hardware (driver's mock), for the TF tree
    ros2 launch xlerobot_navigation robot.launch.py ekf:=true            # + front ZED gyro fused (EKF, config/ekf.yaml)
    ros2 launch xlerobot_navigation robot.launch.py safety:=false        # no lidar proximity stop (bench tests)
    ros2 launch xlerobot_navigation robot.launch.py people:=true         # + safety layer 2 (zed.launch.py detect:=true)

hardware:=ros2_control (default; xlerobot_hardware, docs/ros2_control.md):
    real_hardware.launch.py replaces driver, its own robot_state_publisher (real URDF) and wheel_odometry.py;
    twist_mux's cmd_vel is stamped onto diff_drive_controller, which publishes /odom
        (and odom -> base_footprint unless ekf:=true).
    driver_topics:=true keeps driver's topics (joint_commands, its joint_states and base_velocity)
        for policy and teleop, so skill runner and xlerobot_ros run unchanged.
    Head servos (bus 1, ids 7-8) aren't in the plugin: set head before launching (bus 1 is held while it runs).
hardware:=driver: xlerobot_driver + wheel_odometry.py, as before the switch.
mock_hardware:=true always takes the driver's mock (nothing real is opened), whatever hardware says

safety:=true (default), safety layer 1 (config/collision_monitor.yaml): twist_mux's output goes to cmd_vel_mux,
    and a Nav2 collision monitor passes it on to cmd_vel, slowing within 0.45 m
    and stopping within 0.25 m of an obstacle in the direction of travel (lidar /scan).
    With no scan, base doesn't move: start lidar.launch.py too.
people:=true (with safety:=true), safety layer 2:
        people_guard.py turns ZED person / animal detections into collision monitor's `people` source
        (zones people_slow 0.75 m, people_stop 0.5 m, in direction of travel)
        and stops a running arm skill at ~0.5 m all round.
    Needs both ZEDs with detection (zed.launch.py detect:=true);
        without detections from both, base doesn't move.

Arms are not commanded here
"""
import os
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

sys.path.insert(0, str(Path(__file__).resolve().parent))    # nav_composition.py, installed beside launch files
from nav_composition import lifecycle_manager, nav_nodes    # noqa: E402 - after the path insert


def generate_launch_description():
    share = Path(get_package_share_directory("xlerobot_navigation"))
    urdf = Path(get_package_share_directory("xlerobot_description")) / "urdf" / "xlerobot.urdf.xacro"
    mock = LaunchConfiguration("mock_hardware")
    ekf = LaunchConfiguration("ekf")
    hardware = LaunchConfiguration("hardware")
    safety = LaunchConfiguration("safety")
    people = LaunchConfiguration("people")
    people_on = PythonExpression(["'", safety, "' == 'true' and '", people, "' == 'true'"])
    use_driver = PythonExpression(["'", hardware, "' == 'driver' or '", mock, "' == 'true'"])   # mock: driver's
    hardware_launch = Path(get_package_share_directory("xlerobot_hardware")) / "launch" / "real_hardware.launch.py"
    # Same calibration lookup as LeRobot and real_hardware.launch.py (HF_LEROBOT_HOME, else HF_HOME/lerobot)
    hf_home = os.environ.get("HF_HOME", "~/.cache/huggingface")
    lerobot_home = os.environ.get("HF_LEROBOT_HOME") or os.path.join(hf_home, "lerobot")

    actions = [
        DeclareLaunchArgument("mock_hardware", default_value="false"),
        DeclareLaunchArgument("ekf", default_value="false",
                              description="fuse the front ZED gyro (EKF publishes odom TF)"),
        DeclareLaunchArgument("hardware", default_value="ros2_control", choices=["driver", "ros2_control"],
                              description="servo buses: ros2_control plugin (xlerobot_hardware), or "
                                          "xlerobot_driver; mock_hardware:=true always uses the driver's mock"),
        DeclareLaunchArgument("composition", default_value="true", choices=["true", "false"],
                              description="collision monitor + its lifecycle manager in one process"),
        DeclareLaunchArgument("safety", default_value="true", choices=["true", "false"],
                              description="lidar proximity stop between twist_mux and the base (collision monitor)"),
        DeclareLaunchArgument("people", default_value="false", choices=["true", "false"],
                              description="safety layer 2: ZED person / animal detections slow and stop the base "
                                          "and a running arm skill (people_guard.py)"),
        DeclareLaunchArgument("port1", default_value="/dev/xlerobot_left", description="ros2_control: bus 1"),
        DeclareLaunchArgument("port2", default_value="/dev/xlerobot_right", description="ros2_control: bus 2"),
        DeclareLaunchArgument("calibration_file",
                              default_value=os.path.join(lerobot_home,
                                                         "calibration/robots/xlerobot_2wheels/xlerobot.json"),
                              description="ros2_control: LeRobot calibration"),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": ParameterValue(Command(["xacro ", str(urdf)]), value_type=str)}],
            condition=IfCondition(use_driver),
        ),
        Node(
            package="xlerobot_driver",
            executable="xlerobot_driver",
            parameters=[str(Path(get_package_share_directory("xlerobot_bringup")) / "config" / "driver.yaml"),
                        {"mock_hardware": ParameterValue(mock, value_type=bool)}],
            output="screen",
            condition=IfCondition(use_driver),
        ),
        # Velocity priority (xlerobot_bringup/config/twist_mux.yaml): stop > Foxglove / keyboard > Nav2
        # Its cmd_vel feeds the driver or, with ros2_control, the stamper to diff_drive_controller;
        #   with safety:=true it goes through the collision monitor first (cmd_vel_mux -> cmd_vel)
        Node(package="twist_mux", executable="twist_mux", output="screen",
             parameters=[str(Path(get_package_share_directory("xlerobot_bringup")) / "config" / "twist_mux.yaml")],
             remappings=[("cmd_vel_out",
                          PythonExpression(["'cmd_vel_mux' if '", safety, "' == 'true' else 'cmd_vel'"]))]),
        *nav_nodes("safety_container", [
            {"package": "nav2_collision_monitor", "plugin": "nav2_collision_monitor::CollisionMonitor",
             "executable": "collision_monitor", "name": "collision_monitor",
             "parameters": [str(share / "config" / "collision_monitor.yaml"),
                            {name: ParameterValue(people_on, value_type=bool)    # people source + zones: people:=true
                             for name in ("people.enabled", "people_slow.enabled", "people_stop.enabled")}]},
            lifecycle_manager("lifecycle_manager_safety", ["collision_monitor"])], condition=safety),
        Node(package="xlerobot_navigation", executable="people_guard.py", name="people_guard", output="screen",
             condition=IfCondition(people_on)),
        # With EKF, it publishes odom -> base_footprint and wheel odometry only publishes /odom
        Node(package="xlerobot_navigation", executable="wheel_odometry.py", name="wheel_odometry", output="screen",
             parameters=[{"publish_tf": ParameterValue(PythonExpression(["'", ekf, "' != 'true'"]), value_type=bool)}],
             condition=IfCondition(use_driver)),
        # ros2_control: plugin + controllers;
        #   diff_drive_controller takes twist_mux's cmd_vel (stamped) and publishes /odom
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(hardware_launch)),
                                 launch_arguments={"odom_topic": "/odom", "twist_in": "cmd_vel",
                                                   "driver_topics": "true",
                                                   "odom_tf": PythonExpression(["'", ekf, "' != 'true'"]),
                                                   "port1": LaunchConfiguration("port1"),
                                                   "port2": LaunchConfiguration("port2"),
                                                   "calibration_file": LaunchConfiguration("calibration_file")}.items(),
                                 condition=UnlessCondition(use_driver)),
        Node(package="robot_localization", executable="ekf_node", name="ekf_filter_node", output="screen",
             parameters=[str(share / "config" / "ekf.yaml")], condition=IfCondition(ekf)),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share / "launch" / "zed.launch.py")),
                                 launch_arguments={"rear": "false"}.items(), condition=IfCondition(ekf)),
    ]
    return LaunchDescription(actions)
