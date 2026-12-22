"""Localize on a saved map with AMCL.
     Starts robot (driver, odometry, EKF), lidar with robot mask, map_server, and AMCL under lifecycle manager.

    ros2 launch xlerobot_navigation localization.launch.py map:=/path/to/map.yaml   # gyro fused; Nav2, Foxglove, keys
    ros2 launch xlerobot_navigation localization.launch.py map:=... amcl_params:=<robot profile>/config/amcl_start.yaml
A robot profile package (map, start pose, places, dock) normally wraps this launch

AMCL starts at map origin (where mapping started, config/amcl.yaml): park robot there, same heading.
     From anywhere else set pose with /initialpose (RViz "2D Pose Estimate")
Needs ~/sllidar_ws and ~/zed_ws sourced
"""
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
sys.path.insert(0, str(Path(__file__).resolve().parent))    # nav_composition.py, installed beside launch files
from nav_composition import lifecycle_manager, nav_nodes    # noqa: E402 - after the path insert


def generate_launch_description():
    share = Path(get_package_share_directory("xlerobot_navigation"))
    return LaunchDescription([
        DeclareLaunchArgument("map", description="Map YAML (map_saver_cli output), e.g. from the robot profile"),
        DeclareLaunchArgument("amcl_params", default_value=str(share / "config" / "amcl.yaml"),
                              description="Extra AMCL parameters on top of config/amcl.yaml (e.g. initial_pose)"),
        DeclareLaunchArgument("ekf", default_value="true"),
        DeclareLaunchArgument("mock_hardware", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("composition", default_value="true", choices=["true", "false"],
                              description="servers as components in one process (false: one process each)"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share / "launch" / "robot.launch.py")),
                                 launch_arguments={"ekf": LaunchConfiguration("ekf"),
                                                   "mock_hardware": LaunchConfiguration("mock_hardware")}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share / "launch" / "lidar.launch.py")),
                                 launch_arguments={"filter": "true"}.items()),
        *nav_nodes("localization_container", [
            {"package": "nav2_map_server", "plugin": "nav2_map_server::MapServer", "executable": "map_server",
             "name": "map_server", "parameters": [{"yaml_filename": LaunchConfiguration("map")}]},
            {"package": "nav2_amcl", "plugin": "nav2_amcl::AmclNode", "executable": "amcl", "name": "amcl",
             "parameters": [str(share / "config" / "amcl.yaml"), LaunchConfiguration("amcl_params")]},
            lifecycle_manager("lifecycle_manager_localization", ["map_server", "amcl"])]),
        Node(package="rviz2", executable="rviz2", name="rviz", output="screen",
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
