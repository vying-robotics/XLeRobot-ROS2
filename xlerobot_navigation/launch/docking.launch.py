"""Docking at workbench (Nav2 opennav_docking) with the AprilTag under the table.
     Runs alongside localization and pathplanner (front ZED is already running there via ekf:=true):

    ros2 launch xlerobot_navigation localization.launch.py   # terminal 1
    ros2 launch xlerobot_navigation pathplanner.launch.py    # terminal 2
    ros2 launch xlerobot_navigation docking.launch.py        # terminal 3

    ros2 action send_goal /dock_robot nav2_msgs/action/DockRobot "{dock_id: workbench, navigate_to_staging_pose: true}"
    ros2 action send_goal /undock_robot nav2_msgs/action/UndockRobot "{dock_type: workbench_dock}"
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

IMAGE = "/zed_front/zed_node/rgb/color/rect/image"


def generate_launch_description():
    config = Path(get_package_share_directory("xlerobot_navigation")) / "config"
    return LaunchDescription([
        DeclareLaunchArgument("docking_params", default_value=str(config / "docking.yaml"),
                              description="Extra docking parameters on top of config/docking.yaml: "
                                          "tag-to-dock calibration, dock pose (robot profile)"),
        Node(package="apriltag_ros", executable="apriltag_node", name="apriltag", output="screen",
             parameters=[str(config / "apriltag.yaml")],
             remappings=[("image_rect", IMAGE), ("camera_info", IMAGE.rsplit("/", 1)[0] + "/camera_info")]),
        Node(package="xlerobot_navigation", executable="dock_pose_relay.py", name="dock_pose_relay", output="screen"),
        Node(package="opennav_docking", executable="opennav_docking", name="docking_server", output="screen",
             parameters=[str(config / "docking.yaml"), LaunchConfiguration("docking_params")],
             remappings=[("cmd_vel", "cmd_vel_nav")]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_docking",
             output="screen", parameters=[{"autostart": True, "node_names": ["docking_server"]}]),
    ])
